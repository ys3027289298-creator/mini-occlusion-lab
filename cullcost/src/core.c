
/* cullcost core: scene, max-HZB, structural sweeps, left-endpoint inference. */
#define _POSIX_C_SOURCE 199309L
#include "core.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* ---------- deterministic LCG, so the scene is reproducible ------------- */
static unsigned rng_state;
static unsigned rng_u32(void) {
    rng_state = rng_state * 1103515245u + 12345u;
    return rng_state;
}
static float rng_unit(void) { return (rng_u32() >> 8) / (float)(1u << 24); }

double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/* ---------------- scene --------------------------------------------------
   Depth buffer: background far plane at 0.90, 40 occluders near 0.25.
   Objects are screen-space boxes whose nearest depth spans 0.30..0.80.
   Objects fully behind an occluder are cullable; partial overlap is not.     */
#define N_OCC 40
#define OCC_HALF 20

void scene_build(Obj* objs, float* depth, unsigned seed) {
    rng_state = seed;
    for (int i = 0; i < SIDE * SIDE; i++) depth[i] = 0.90f;

    int occ_cx[N_OCC], occ_cy[N_OCC];
    (void)occ_cx; (void)occ_cy;
    for (int o = 0; o < N_OCC; o++) {
        int cx = OCC_HALF + (int)(rng_unit() * (SIDE - 2 * OCC_HALF));
        int cy = OCC_HALF + (int)(rng_unit() * (SIDE - 2 * OCC_HALF));
        occ_cx[o] = cx; occ_cy[o] = cy;
        for (int y = cy - OCC_HALF; y <= cy + OCC_HALF; y++)
            for (int x = cx - OCC_HALF; x <= cx + OCC_HALF; x++)
                if (x >= 0 && y >= 0 && x < SIDE && y < SIDE)
                    depth[y * SIDE + x] = 0.25f;
    }

    for (int i = 0; i < N_OBJ; i++) {
        Obj* o = &objs[i];
        int w = 6 + (int)(rng_unit() * 10);          /* 6..15 px */
        int h = 6 + (int)(rng_unit() * 10);
        o->x0 = (int)(rng_unit() * (SIDE - w));
        o->y0 = (int)(rng_unit() * (SIDE - h));
        o->x1 = o->x0 + w - 1;
        o->y1 = o->y0 + h - 1;
        o->min_depth = 0.30f + rng_unit() * 0.50f;   /* 0.30..0.80 */
        o->batch = i / BATCH_K;
        o->state_group = i / OBJ_PER_GROUP;
        o->first_cull_level = -1;
    }
}

/* ---------------- max-depth HZB pyramid --------------------------------- */
int hzb_build_max(const float* src, float* levels, int* offsets) {
    offsets[0] = 0;
    memcpy(levels, src, (size_t)SIDE * SIDE * sizeof(float));
    int n = 1, cw = SIDE, ch = SIDE;
    while ((cw > 1 || ch > 1) && n < MAX_LEVELS) {
        int nw = cw > 1 ? cw / 2 : 1;
        int nh = ch > 1 ? ch / 2 : 1;
        offsets[n] = offsets[n - 1] + cw * ch;
        const float* prev = levels + offsets[n - 1];
        float* cur = levels + offsets[n];
        for (int y = 0; y < nh; y++) {
            for (int x = 0; x < nw; x++) {
                float m = -1e30f;
                for (int dy = 0; dy < 2; dy++)
                    for (int dx = 0; dx < 2; dx++) {
                        int sx = x * 2 + dx, sy = y * 2 + dy;
                        if (sx < cw && sy < ch) {
                            float v = prev[sy * cw + sx];
                            if (v > m) m = v;
                        }
                    }
                cur[y * nw + x] = m;
            }
        }
        cw = nw; ch = nh; n++;
    }
    return n;
}

/* conservative query at an explicit pyramid level: read every level-space
   texel the rect covers; cull only if the largest stored depth is still in
   front of the box's nearest depth.  Finer levels cover the rect with more
   texels, so the max is smaller and more objects get culled: the cull set is
   nested across levels, which makes cull strength monotone in the level.     */
int hzb_query_cull(const float* levels, const int* offsets, int level,
                   int x0, int y0, int x1, int y1, float min_depth,
                   long long* reads) {
    int nw = SIDE >> level, nh = SIDE >> level;
    int tx0 = x0 >> level, ty0 = y0 >> level;
    int tx1 = x1 >> level, ty1 = y1 >> level;
    if (tx1 >= nw) tx1 = nw - 1;
    if (ty1 >= nh) ty1 = nh - 1;
    const float* lv = levels + offsets[level];
    float worst = -1e30f;
    long long r = 0;
    for (int ty = ty0; ty <= ty1; ty++)
        for (int tx = tx0; tx <= tx1; tx++) {
            float v = lv[ty * nw + tx];
            if (v > worst) worst = v;
            r++;
        }
    if (reads) *reads = r;
    return min_depth > worst ? 1 : 0;
}

/* ---------------- structural accounting --------------------------------- */
static void reset_stats(LevelStat* s, int level) {
    memset(s, 0, sizeof(*s));
    s->level = level;
}

/* realistic path: partial culling breaks the merged batch into per-survivor
   draw calls; a fully culled batch disappears; an intact batch stays at 1.
   Levels are swept coarse -> fine so first_cull_level records each object's
   threshold: the coarsest level that culls it.                              */
void sweep_realistic(const Obj* objs_in, const float* levels,
                     const int* offsets, LevelStat* stats, Obj* objs_work) {
    memcpy(objs_work, objs_in, (size_t)N_OBJ * sizeof(Obj));
    int alive[N_BATCH];
    for (int L = MAX_LEVELS - 1; L >= 0; L--) {
        reset_stats(&stats[L], L);
        int culled = 0;
        memset(alive, 0, sizeof(alive));
        for (int i = 0; i < N_OBJ; i++) {
            Obj* o = &objs_work[i];
            long long r = 0;
            int kill = hzb_query_cull(levels, offsets, L,
                                      o->x0, o->y0, o->x1, o->y1,
                                      o->min_depth, &r);
            stats[L].texels += r;
            if (kill) {
                culled++;
                if (o->first_cull_level < 0) o->first_cull_level = L;
            } else {
                alive[o->batch]++;
            }
        }
        int broken = 0, dc_delta = 0, groups = 0;
        char group_alive[N_GROUP];
        memset(group_alive, 0, N_GROUP);
        for (int b = 0; b < N_BATCH; b++) {
            if (alive[b] == 0) {
                dc_delta -= 1;                       /* whole batch gone      */
            } else if (alive[b] < BATCH_K) {
                broken++;                            /* batch split open      */
                dc_delta += alive[b] - 1;            /* 1 call -> alive calls */
                int g = (b * BATCH_K) / OBJ_PER_GROUP;
                group_alive[g] = 1;
            } else {
                int g = (b * BATCH_K) / OBJ_PER_GROUP;
                group_alive[g] = 1;
            }
        }
        for (int g = 0; g < N_GROUP; g++) groups += group_alive[g];
        stats[L].culled = culled;
        stats[L].broken_batches = broken;
        stats[L].dc_delta = dc_delta;
        stats[L].groups_surviving = groups;
    }
}

/* merge-locked path: a batch always costs one call while any member lives.
   Draw-call count only drops when a whole batch is culled, so it never
   interacts with breakup: the right endpoint can be measured directly.      */
void sweep_mergelocked(const Obj* objs_in, const float* levels,
                       const int* offsets, LevelStat* stats) {
    for (int L = 0; L < MAX_LEVELS; L++) {
        reset_stats(&stats[L], L);
        int culled = 0;
        int alive[N_BATCH];
        memset(alive, 0, sizeof(alive));
        for (int i = 0; i < N_OBJ; i++) {
            const Obj* o = &objs_in[i];
            long long r = 0;
            int kill = hzb_query_cull(levels, offsets, L,
                                      o->x0, o->y0, o->x1, o->y1,
                                      o->min_depth, &r);
            stats[L].texels += r;
            if (kill) culled++;
            else alive[o->batch]++;
        }
        int dc_delta = 0, groups = 0;
        char group_alive[N_GROUP];
        memset(group_alive, 0, N_GROUP);
        for (int b = 0; b < N_BATCH; b++) {
            if (alive[b] == 0) dc_delta -= 1;
            else {
                int g = (b * BATCH_K) / OBJ_PER_GROUP;
                group_alive[g] = 1;
            }
        }
        for (int g = 0; g < N_GROUP; g++) groups += group_alive[g];
        stats[L].culled = culled;
        stats[L].dc_delta = dc_delta;
        stats[L].groups_surviving = groups;
    }
}

/* left endpoint, inferred without timing.
   Strength sweeps coarse -> fine (level MAX_LEVELS-1 -> 0).  A batch breaks
   the moment its easiest-to-cull member crosses its threshold, so the first
   breakup anywhere sits at the coarsest level that culls anything, i.e. the
   largest per-object threshold.  Only the threshold table and batch membership
   are used here -- no timing data can enter this number.                    */
int infer_left_endpoint(const Obj* objs, const LevelStat* stats,
                        double* cull_frac_out, int* breaking_batch_out) {
    int level = -1, victim = -1;
    for (int i = 0; i < N_OBJ; i++) {
        int t = objs[i].first_cull_level;
        if (t > level) { level = t; victim = i; }
    }
    if (level < 0) {                                  /* nothing is cullable */
        if (cull_frac_out) *cull_frac_out = 0.0;
        if (breaking_batch_out) *breaking_batch_out = -1;
        return -1;
    }
    if (cull_frac_out)
        *cull_frac_out = (double)stats[level].culled / N_OBJ;
    if (breaking_batch_out && victim >= 0)
        *breaking_batch_out = objs[victim].batch;
    return level;
}
