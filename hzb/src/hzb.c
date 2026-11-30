
/* hzb: hierarchical depth buffer (max pyramid) with conservative top-down
   occlusion queries.

   Depth convention (matches this lab): SMALLER depth == CLOSER. An object is
   fully occluded only when its nearest point is farther than the FARTHEST
   already-drawn surface over every texel its footprint covers:
       occluded  <=>  z_obj > maxbuf(footprint)
   For reversed-Z (larger == closer) swap every max for a min and flip the
   comparison; the proof structure is identical. */
#include <stdio.h>
#include <string.h>

#define MAXDIM 256
#define MAX_LEVELS 16
#define NEAR_SENTINEL 1e-30f   /* "no surface here": closest possible, so it
                                  can never push a max up and cause a false
                                  cull */

/* ---------- max-pyramid construction ---------- */

/* Build a max-depth pyramid. levels[0] holds a copy of src; each higher level
   is the 2x2 max of the level below. Odd dimensions and missing children use
   the near sentinel, so empty texels never inflate a max.
   Returns number of levels, or negative on bad arguments. */
static int hzb_build(const float* src, int w, int h,
                     float* levels, int* offsets, int max_levels) {
    if (!src || !levels || !offsets) return -1;
    if (w <= 0 || h <= 0 || w > MAXDIM || h > MAXDIM || max_levels <= 0) return -2;

    offsets[0] = 0;
    memcpy(levels, src, (size_t)w * h * sizeof(float));
    int cw = w, ch = h, n = 1;

    while ((cw > 1 || ch > 1) && n < max_levels) {
        int nw = cw > 1 ? cw / 2 : 1;
        int nh = ch > 1 ? ch / 2 : 1;
        offsets[n] = offsets[n - 1] + cw * ch;
        const float* prev = levels + offsets[n - 1];
        float* cur = levels + offsets[n];

        for (int y = 0; y < nh; y++) {
            for (int x = 0; x < nw; x++) {
                float m = NEAR_SENTINEL;
                for (int dy = 0; dy < 2; dy++) {
                    for (int dx = 0; dx < 2; dx++) {
                        int sx = x * 2 + dx, sy = y * 2 + dy;
                        if (sx < cw && sy < ch) {
                            float v = prev[sy * cw + sx];
                            if (v > m) m = v;   /* max */
                        }
                    }
                }
                cur[y * nw + x] = m;
            }
        }
        cw = nw; ch = nh; n++;
    }
    return n;
}

static int level_dim(int full, int lvl) {
    int d = full >> lvl;
    return d < 1 ? 1 : d;
}

/* ---------- query statistics / cost accounting ---------- */

typedef struct {
    int level_reached;   /* finest level the descent reached (0 == full res) */
    int texels_read;     /* total pyramid texels sampled for this query */
    int budget_hit;      /* 1 if the floor level stopped the descent */
} hzb_stats;

/* Conservative hierarchical occlusion query.
   (x0,y0)-(x1,y1) is the object's screen rect, clamped to the viewport.
   z_obj is the object's NEAREST depth (small = close).
   floor_level: do not descend below this level; if still undecided there the
                object is kept visible. floor_level=0 means "no budget cap".
   Returns 1 visible, 0 culled, negative on bad arguments. */
static int hzb_query(const float* levels, const int* offsets, int levels_n,
                     int w, int h, float z_obj,
                     int x0, int y0, int x1, int y1,
                     int floor_level, hzb_stats* st) {
    if (!levels || !offsets || levels_n <= 0) return -1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 >= w) x1 = w - 1;
    if (y1 >= h) y1 = h - 1;
    if (x0 > x1 || y0 > y1) return 1;   /* fully offscreen: keep, no false cull */
    if (floor_level < 0) floor_level = 0;
    if (floor_level >= levels_n) floor_level = levels_n - 1;

    int reads = 0;
    int top = levels_n - 1;
    for (int lvl = top; lvl >= 0; lvl--) {
        int lw = level_dim(w, lvl), lh = level_dim(h, lvl);
        /* outward-rounded conservative footprint: never drop a covered texel */
        int tx0 = x0 >> lvl, ty0 = y0 >> lvl;
        int tx1 = x1 >> lvl, ty1 = y1 >> lvl;
        if (tx0 >= lw) tx0 = lw - 1;
        if (tx1 >= lw) tx1 = lw - 1;
        if (ty0 >= lh) ty0 = lh - 1;
        if (ty1 >= lh) ty1 = lh - 1;

        const float* lv = levels + offsets[lvl];
        float m = NEAR_SENTINEL;
        for (int ty = ty0; ty <= ty1; ty++) {
            for (int tx = tx0; tx <= tx1; tx++) {
                float v = lv[ty * lw + tx];
                if (v > m) m = v;
                reads++;
            }
        }

        if (z_obj > m) {                 /* nearest point beyond farthest surface */
            if (st) { st->level_reached = lvl; st->texels_read = reads;
                      st->budget_hit = 0; }
            return 0;                    /* culled */
        }
        if (lvl == floor_level) {        /* budget floor: keep, never false-cull */
            if (st) { st->level_reached = lvl; st->texels_read = reads;
                      st->budget_hit = (lvl > 0); }
            return 1;
        }
    }
    if (st) { st->level_reached = 0; st->texels_read = reads; st->budget_hit = 0; }
    return 1;
}

/* ---------- brute-force ground truth: max over every covered level-0 texel ---------- */

static int brute_visible(const float* src, int w, int h, float z_obj,
                         int x0, int y0, int x1, int y1) {
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 >= w) x1 = w - 1;
    if (y1 >= h) y1 = h - 1;
    if (x0 > x1 || y0 > y1) return 1;
    float m = NEAR_SENTINEL;
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) {
            float v = src[y * w + x];
            if (v > m) m = v;
        }
    return (z_obj > m) ? 0 : 1;
}

/* deterministic LCG so same inputs give same outputs (and a repeatable test) */
static unsigned long rng_state;
static float rng_float(void) {
    rng_state = rng_state * 1103515245UL + 12345UL;
    return (float)((rng_state >> 8) & 0xffffffUL) / (float)0xffffff;
}

/* ---------- test harness ---------- */

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

int main(void) {
    enum { W = 8, H = 8 };
    float src[W * H];
    for (int i = 0; i < W * H; i++) src[i] = 1.0f;
    src[0] = 0.25f;   /* one very close surface in the corner */

    static float levels[MAXDIM * MAXDIM * 2];
    int offsets[MAX_LEVELS];
    int n = hzb_build(src, W, H, levels, offsets, MAX_LEVELS);
    check("build_levels", n > 1);
    check("level0_is_source", levels[offsets[0]] == 0.25f);

    /* the maximum (farthest) value must propagate up, not the minimum */
    float top = levels[offsets[n - 1]];
    check("max_propagates", top == 1.0f);

    hzb_stats st = {0};

    /* object farther than the farthest surface in its rect: culled */
    check("farther_culled",
          hzb_query(levels, offsets, n, W, H, 2.0f, 2, 2, 5, 5, 0, &st) == 0);

    /* object closer than every surface: visible */
    check("closer_visible",
          hzb_query(levels, offsets, n, W, H, 0.1f, 2, 2, 5, 5, 0, &st) == 1);

    /* equal depth counts as visible (strict > required to cull) */
    check("equal_depth_visible",
          hzb_query(levels, offsets, n, W, H, 1.0f, 2, 2, 5, 5, 0, &st) == 1);

    /* THE REGRESSION CASE: object overlaps only PART of a region whose min
       comes from a neighboring closer surface. Old min-pyramid/single-texel
       logic false-culled this; the max pyramid must keep it. The object sits
       over the corner texel (0.25, close) but extends into 1.0 texels: its
       nearest depth 0.9 is closer than the 1.0 surfaces -> must be visible. */
    int part = hzb_query(levels, offsets, n, W, H, 0.9f, 0, 0, 2, 2, 0, &st);
    check("partial_overlap_no_false_cull", part == 1);
    check("partial_overlap_descends", st.level_reached == 0);

    /* ---- cost bounds. Two distinct cases must not be conflated: ----
       Small footprint: at every visited level it spans <= 2x2 texels, so each
       level costs <= 4 reads and the total is O(log): <= 1 + 4*L.
       Large footprint that descends to level 0: level l costs n/4^l texels,
       summing to n + n/4 + n/16 + ... < 4n/3 -- a constant factor over brute
       force, never a worse asymptotic order. */
    int L = n - 1;

    /* small object (2x2 at level 0), forced to descend all the way: each level
       spans at most 2x2, so the logarithmic 1 + 4*L bound applies */
    hzb_query(levels, offsets, n, W, H, 0.5f, 0, 0, 1, 1, 0, &st);
    check("small_object_log_reads", st.texels_read <= 1 + 4 * L);

    /* large full-screen object forced to level 0: reads n + n/4 + ... < 4n/3 */
    hzb_query(levels, offsets, n, W, H, 0.5f, 0, 0, W - 1, H - 1, 0, &st);
    int n_cov = W * H;
    int geom = n_cov + n_cov / 4 + n_cov / 16 + n_cov / 64; /* 64+16+4+1 = 85 */
    check("large_object_constant_factor",
          st.texels_read == geom && st.texels_read <= (4 * n_cov) / 3 + 1);

    /* budget cap: the floor blocks entry into the fine levels where a large
       footprint would explode, so reads stay bounded by the floor footprint.
       Full-screen rect stopped at floor 2 visits only levels L..2. */
    hzb_stats bst = {0};
    hzb_query(levels, offsets, n, W, H, 0.5f, 0, 0, W - 1, H - 1, 2, &bst);
    int n_floor = level_dim(W, 2) * level_dim(H, 2);   /* 2x2 = 4 texels */
    check("budget_caps_reads", bst.texels_read <= (4 * n_floor) / 3 + 1);
    check("budget_keeps_when_undecided", bst.budget_hit == 1);

    /* determinism: same inputs twice -> identical decision and stats */
    hzb_stats s1, s2;
    int r1 = hzb_query(levels, offsets, n, W, H, 0.73f, 1, 1, 6, 6, 0, &s1);
    int r2 = hzb_query(levels, offsets, n, W, H, 0.73f, 1, 1, 6, 6, 0, &s2);
    check("deterministic", r1 == r2 && s1.texels_read == s2.texels_read &&
                           s1.level_reached == s2.level_reached);

    /* fuzz: hierarchical query must agree with brute force on every case.
       With an exact max pyramid and conservative footprints the decisions are
       identical (not merely "no false cull"); the budget variant may only
       under-cull. */
    rng_state = 0x1234abcdUL;
    int mismatch = 0, budget_false_cull = 0, trials = 4000;
    for (int t = 0; t < trials; t++) {
        for (int i = 0; i < W * H; i++) src[i] = 0.1f + rng_float() * 0.9f;
        int n2 = hzb_build(src, W, H, levels, offsets, MAX_LEVELS);
        int x0 = (int)(rng_float() * W);
        int y0 = (int)(rng_float() * H);
        int x1 = x0 + (int)(rng_float() * (W - x0));
        int y1 = y0 + (int)(rng_float() * (H - y0));
        float z = 0.05f + rng_float() * 1.0f;

        int truth = brute_visible(src, W, H, z, x0, y0, x1, y1);
        int hier  = hzb_query(levels, offsets, n2, W, H, z, x0, y0, x1, y1, 0, &st);
        int capped = hzb_query(levels, offsets, n2, W, H, z, x0, y0, x1, y1, 1, &st);

        if (truth != hier) mismatch++;
        /* capped says culled only if brute force also says culled */
        if (capped == 0 && truth == 1) budget_false_cull++;
    }
    check("fuzz_matches_bruteforce", mismatch == 0);
    check("fuzz_budget_never_false_culls", budget_false_cull == 0);

    check("bad_dims", hzb_build(src, 0, H, levels, offsets, MAX_LEVELS) == -2);
    check("bad_query", hzb_query(NULL, offsets, n, W, H, 1.0f, 0, 0, 3, 3, 0, &st) == -1);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
