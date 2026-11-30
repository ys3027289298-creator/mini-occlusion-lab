/*
 * occ: deterministic-occlusion replay bench.
 *
 * Builds a fixed battle scene (N objects, F frames), runs the same culling
 * pipeline (frustum -> hzb conservative occlusion -> lod w/ hysteresis) under
 * two schedulers, and measures determinism, scheduling cost, instrumentation
 * observer effect, and float accumulation-order sensitivity.
 *
 * Modes:
 *   sync          serial: build depth/hzb, cull, consume visible set, all in frame
 *   async-raw     workers cull, results consumed in completion order (nondeterministic)
 *   async-sorted  workers cull, per-frame cache sorted by id, consumed by frame number
 *
 * Output: KEY=VALUE lines on stdout for the python aggregator.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <time.h>
#include <pthread.h>
#include <unistd.h>
#include <sched.h>

/* ---------------- knobs ---------------- */
#define MAX_OBJ      4096
#define MAX_VISIBLE  MAX_OBJ
#define DEPTH_W      256
#define DEPTH_H      256
#define HZB_LEVELS   12
#define N_LOD        3
#define LOD_TH0      200.0f
#define LOD_TH1      50.0f
#define LOD_MARGIN   10.0f
#define FOVY         1.0f          /* radians (~57 deg) */
#define SCREEN_H     1080
#define NEAR_Z       0.1f
#define FAR_Z        100.0f
#define BAND_REL     0.02f         /* boundary band: 2% of the flip margin */
#define MAX_FRAMES   2048
#define MAX_WORKERS  16
#define TRACE_SLOTS  (MAX_OBJ * 3 * 3)   /* ~3 frames x 3 stages per object */

/* ---------------- prng ---------------- */
static uint64_t rng_state;
static uint32_t rng_u32(void) {
    uint64_t x = rng_state;
    x ^= x << 13; x ^= x >> 7; x ^= x << 17;
    rng_state = x;
    return (uint32_t)(x >> 11);
}
static float rng_f(float lo, float hi) {
    float t = (rng_u32() >> 8) * (1.0f / 16777216.0f);
    return lo + t * (hi - lo);
}

/* ---------------- scene ---------------- */
typedef struct { float x, y, z, r; } Obj;
typedef struct { float x, y, z, r; } Occ;
typedef struct { float cx, cy, cz, hx, hy, hz; } Box;
typedef struct { float nx, ny, nz, d; } Plane;

static Obj objs[MAX_OBJ];
static Occ occs[64];
static int n_obj, n_occ;
static int g_heavy;              /* per-object work multiplier (sub-cell tests) */
static float g_ulp;              /* injected relative perturb (float-order proxy) */
static uint8_t frame_bits[MAX_FRAMES][(MAX_OBJ + 7) / 8];

/* camera at frame f: deterministic orbit + bob */
typedef struct {
    float px, py, pz;       /* eye */
    float fx, fy, fz;       /* forward (unit) */
    float ux, uy, uz;       /* right (unit) */
    float vx, vy, vz;       /* up (unit) */
} Cam;

static void camera_at(int f, Cam* c) {
    float a = f * 0.02f;
    c->px = 30.0f * cosf(a);
    c->py = 8.0f + 2.0f * sinf(f * 0.013f);
    c->pz = 30.0f * sinf(a);
    /* look at origin */
    float fl = sqrtf(c->px*c->px + c->py*c->py + c->pz*c->pz);
    c->fx = -c->px / fl; c->fy = -c->py / fl; c->fz = -c->pz / fl;
    /* right = normalize(cross(forward, worldup)) */
    float wx = c->fy*0.0f - c->fz*1.0f;
    float wy = c->fz*0.0f - c->fx*0.0f;
    float wz = c->fx*1.0f - c->fy*0.0f;
    float wl = sqrtf(wx*wx + wy*wy + wz*wz);
    c->ux = wx/wl; c->uy = wy/wl; c->uz = wz/wl;
    /* up = cross(right, forward) */
    c->vx = c->uy*c->fz - c->uz*c->fy;
    c->vy = c->uz*c->fx - c->ux*c->fz;
    c->vz = c->ux*c->fy - c->uy*c->fx;
}

/* project world point to screen + linear depth */
static int project(const Cam* c, float wx, float wy, float wz,
                   float* sx, float* sy, float* lin) {
    float rx = wx - c->px, ry = wy - c->py, rz = wz - c->pz;
    float cx = rx*c->ux + ry*c->uy + rz*c->uz;   /* camera-space x */
    float cy = rx*c->vx + ry*c->vy + rz*c->vz;
    float cz = rx*c->fx + ry*c->fy + rz*c->fz;   /* forward depth */
    if (cz <= NEAR_Z) return 0;
    float t = tanf(FOVY * 0.5f);
    *sx = (DEPTH_W * 0.5f) + (cx / (cz * t)) * (DEPTH_W * 0.5f);
    *sy = (DEPTH_H * 0.5f) - (cy / (cz * t)) * (DEPTH_H * 0.5f);
    *lin = cz;
    return 1;
}

/* ---------------- frustum planes ---------------- */
/* six Gribb-Hartmann planes, normals point INTO the frustum so that
   inside iff n.p + d >= 0. t = tan(fovy/2), tx = t * aspect. */
static void frustum_planes(const Cam* c, Plane pl[6]) {
    float t = tanf(FOVY * 0.5f);
    float aspect = 1.0f;
    float tx = t * aspect;
    float ex = c->px, ey = c->py, ez = c->pz;
    /* near: inward normal = +forward, through eye + fwd*NEAR */
    pl[0] = (Plane){ c->fx, c->fy, c->fz,
                     -(c->fx*ex + c->fy*ey + c->fz*ez) - NEAR_Z };
    /* far: inward normal = -forward, through eye + fwd*FAR */
    pl[1] = (Plane){ -c->fx, -c->fy, -c->fz,
                     c->fx*ex + c->fy*ey + c->fz*ez + FAR_Z };
    /* left: inward normal = normalize(right*tx + forward) */
    {
        float nx = c->ux*tx + c->fx, ny = c->uy*tx + c->fy, nz = c->uz*tx + c->fz;
        float il = 1.0f / sqrtf(nx*nx+ny*ny+nz*nz);
        nx*=il; ny*=il; nz*=il;
        pl[2] = (Plane){ nx, ny, nz, -(nx*ex+ny*ey+nz*ez) };
    }
    /* right: inward normal = normalize(-right*tx + forward) */
    {
        float nx = -c->ux*tx + c->fx, ny = -c->uy*tx + c->fy, nz = -c->uz*tx + c->fz;
        float il = 1.0f / sqrtf(nx*nx+ny*ny+nz*nz);
        nx*=il; ny*=il; nz*=il;
        pl[3] = (Plane){ nx, ny, nz, -(nx*ex+ny*ey+nz*ez) };
    }
    /* bottom: inward normal = normalize(up*t + forward) */
    {
        float nx = c->vx*t + c->fx, ny = c->vy*t + c->fy, nz = c->vz*t + c->fz;
        float il = 1.0f / sqrtf(nx*nx+ny*ny+nz*nz);
        nx*=il; ny*=il; nz*=il;
        pl[4] = (Plane){ nx, ny, nz, -(nx*ex+ny*ey+nz*ez) };
    }
    /* top: inward normal = normalize(-up*t + forward) */
    {
        float nx = -c->vx*t + c->fx, ny = -c->vy*t + c->fy, nz = -c->vz*t + c->fz;
        float il = 1.0f / sqrtf(nx*nx+ny*ny+nz*nz);
        nx*=il; ny*=il; nz*=il;
        pl[5] = (Plane){ nx, ny, nz, -(nx*ex+ny*ey+nz*ez) };
    }
}

/* float accumulation order: 0 = serial ((a+b)+c)+d, 1 = reassoc a+(b+(c+d)).
   g_ulp adds a deterministic relative perturb, modeling the worst-case delta a
   different summation order can produce (a few ulp); used to size tolerance K. */
static float plane_dist(const Plane* p, float x, float y, float z, int forder) {
    float base;
    if (forder == 0)
        base = ((p->nx*x + p->ny*y) + p->nz*z) + p->d;
    else
        base = p->nx*x + (p->ny*y + (p->nz*z + p->d));
    if (g_ulp != 0.0f) {
        /* sign alternates by cell so it is reproducible, not a global bias */
        int cell = ((int)(fabsf(x)*13.0f) + (int)(fabsf(y)*7.0f)
                  + (int)(fabsf(z)*5.0f)) & 1;
        float mag = g_ulp * (fabsf(base) + fabsf(p->d) + 1.0f);
        base += cell ? mag : -mag;
    }
    return base;
}

static int box_vs_plane(const Plane* p, const Box* b, int forder) {
    float r = fabsf(p->nx)*b->hx + fabsf(p->ny)*b->hy + fabsf(p->nz)*b->hz;
    float d = plane_dist(p, b->cx, b->cy, b->cz, forder);
    if (d + r < 0.0f) return 0;
    if (d - r > 0.0f) return 2;
    return 1;
}

static int box_vs_frustum(const Plane pl[6], const Box* b, int forder) {
    int worst = 2;
    for (int i = 0; i < 6; i++) {
        int r = box_vs_plane(&pl[i], b, forder);
        if (r == 0) return 0;
        if (r == 1) worst = 1;
    }
    return worst;
}

/* ---------------- per-frame job (also the cache/snapshot unit) ---------------- */
typedef struct {
    int frame;
    Cam cam;
    Plane pl[6];
    int hzb_n;
    float hzb_levels[DEPTH_W * DEPTH_H * 2];
    int hzb_off[HZB_LEVELS];
    int forder;
    int trace;
    int8_t lod_state[MAX_OBJ];       /* hysteresis state, snapshotted per frame */
    uint32_t vis[MAX_VISIBLE];
    int n_vis;
    int near_plane, near_lod;
} Job;

/* one per-object async query result; the frame-keyed output ring is one
   entry per frame, holding every object's answer for that frame */
typedef struct {
    int frame;
    int8_t res[MAX_OBJ];            /* 1 visible, 0 culled */
    int8_t lod[MAX_OBJ];
    int ready;
    int n_vis;
    int n_late;
    uint64_t finish_ns;
} QFrame;

/* ---------------- depth + hzb ---------------- */
static float depth_buf[DEPTH_W * DEPTH_H];

static void render_depth(const Cam* c, int frame) {
    for (int i = 0; i < DEPTH_W*DEPTH_H; i++) depth_buf[i] = FAR_Z;
    for (int k = 0; k < n_occ; k++) {
        Occ* q = &occs[k];
        float sx, sy, lin;
        if (!project(c, q->x, q->y, q->z, &sx, &sy, &lin)) continue;
        float t = tanf(FOVY*0.5f);
        float rad = (q->r * (DEPTH_H*0.5f)) / (lin * t);
        int x0 = (int)(sx-rad), x1 = (int)(sx+rad);
        int y0 = (int)(sy-rad), y1 = (int)(sy+rad);
        if (x0 < 0) x0 = 0;
        if (y0 < 0) y0 = 0;
        if (x1 >= DEPTH_W) x1 = DEPTH_W-1;
        if (y1 >= DEPTH_H) y1 = DEPTH_H-1;
        for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++)
                if (lin < depth_buf[y*DEPTH_W+x])
                    depth_buf[y*DEPTH_W+x] = lin;
    }
    (void)frame;
}

static int box_visible_hzb(const Job* j, float min_depth,
                           int x0, int y0, int x1, int y1) {
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 >= DEPTH_W) x1 = DEPTH_W-1;
    if (y1 >= DEPTH_H) y1 = DEPTH_H-1;
    if (x0 > x1 || y0 > y1) return 1;
    int lvl = 0, cw = DEPTH_W, ch = DEPTH_H;
    while (cw > 2 && ch > 2 && lvl < j->hzb_n-1) { cw/=2; ch/=2; lvl++; }
    const float* lv = j->hzb_levels + j->hzb_off[lvl];
    int nw = DEPTH_W >> lvl; if (nw < 1) nw = 1;
    int nh = DEPTH_H >> lvl; if (nh < 1) nh = 1;
    int tx = x0 >> lvl, ty = y0 >> lvl;
    if (tx >= nw) tx = nw-1;
    if (ty >= nh) ty = nh-1;
    float d = lv[ty*nw+tx];
    return (min_depth <= d) ? 1 : 0;
}

/* build pyramid into a job-local snapshot (safe across in-flight frames) */
static int hzb_build_into(Job* j) {
    int n = 0, cw = DEPTH_W, ch = DEPTH_H;
    j->hzb_off[0] = 0;
    memcpy(j->hzb_levels, depth_buf, sizeof(depth_buf));
    n = 1;
    while ((cw > 1 || ch > 1) && n < HZB_LEVELS) {
        int nw = cw > 1 ? cw/2 : 1;
        int nh = ch > 1 ? ch/2 : 1;
        j->hzb_off[n] = j->hzb_off[n-1] + cw*ch;
        const float* prev = j->hzb_levels + j->hzb_off[n-1];
        float* cur = j->hzb_levels + j->hzb_off[n];
        for (int y = 0; y < nh; y++)
            for (int x = 0; x < nw; x++) {
                float m = 1e30f;
                for (int dy = 0; dy < 2; dy++)
                    for (int dx = 0; dx < 2; dx++) {
                        int sx = x*2+dx, sy = y*2+dy;
                        if (sx < cw && sy < ch) {
                            float v = prev[sy*cw+sx];
                            if (v < m) m = v;
                        }
                    }
                cur[y*nw+x] = m;
            }
        cw = nw; ch = nh; n++;
    }
    j->hzb_n = n;
    return n;
}

/* ---------------- lod ---------------- */
static int projected_pixels(float s, float d, float* out) {
    float t = tanf(FOVY*0.5f);
    *out = s * SCREEN_H / (2.0f * d * t);
    return 0;
}
static int pick_level(float px) {
    if (px >= LOD_TH0) return 0;
    if (px >= LOD_TH1) return 1;
    return 2;
}
static int pick_hyst(float px, int current) {
    int next = pick_level(px);
    if (next == current) return current;
    float th = next < current ? LOD_TH0 : LOD_TH1;
    if (fabsf(px - th) < LOD_MARGIN) return current;
    return next;
}

/* ---------------- tracing ---------------- */
enum { TRACE_NONE=0, TRACE_SUMMARY=1, TRACE_FULL=2 };
typedef struct {
    int frame, id, stage, result;     /* stage: 0 frustum 1 hzb 2 lod */
    float v0, v1, v2;
} TraceRec;
static TraceRec* trace_buf;
static long trace_count;
static long trace_cap;
/* full tracing also formats a per-step line into this sink, modeling the
   serialization cost of real state logging; sink stays live but is tiny */
static char trace_sink[128];
static volatile long trace_sink_sum;

static void trace_emit(int frame, int id, int stage, int result,
                       float v0, float v1, float v2, int trace) {
    if (trace == TRACE_NONE) return;
    if (trace_count < trace_cap) {
        TraceRec* r = &trace_buf[trace_count++];
        r->frame = frame; r->id = id; r->stage = stage; r->result = result;
        r->v0 = v0; r->v1 = v1; r->v2 = v2;
    }
    if (trace == TRACE_FULL) {
        /* per-step formatting: this is the cost that perturbs timing */
        int n = snprintf(trace_sink, sizeof(trace_sink),
                         "f=%d id=%d st=%d r=%d v=%.6f,%.6f,%.6f",
                         frame, id, stage, result, v0, v1, v2);
        trace_sink_sum += n;
    }
}

/* ---------------- culling of one object ---------------- */
/* returns 1 if visible (any lod), fills *lod; also records boundary metrics */
static int cull_one(int frame, int id, const Cam* c, Job* j,
                    int forder, int trace, int* lod,
                    int* near_plane, int* near_lod) {
    Obj* o = &objs[id];
    Box b = { o->x, o->y, o->z, o->r, o->r, o->r };
    int fr = box_vs_frustum(j->pl, &b, forder);
    trace_emit(frame, id, 0, fr, 0,0,0, trace);
    if (fr == 0) { *lod = -1; return 0; }

    float sx0, sy0, l0, sx1, sy1, l1;
    project(c, o->x-o->r, o->y-o->r, o->z-o->r, &sx0, &sy0, &l0);
    project(c, o->x+o->r, o->y+o->r, o->z+o->r, &sx1, &sy1, &l1);
    int vis = box_visible_hzb(j, l0, (int)sx0,(int)sy0,(int)sx1,(int)sy1);
    /* heavy: force g_heavy conservative sub-cell tests (all run, results OR'd;
       models a finer occluder test). sink prevents the compiler eliding them. */
    if (g_heavy > 1) {
        float spanx = (sx1 - sx0) / (float)g_heavy;
        float spany = (sy1 - sy0) / (float)g_heavy;
        volatile int sink = 0;
        for (int k = 0; k < g_heavy; k++) {
            int cell = box_visible_hzb(j, l0,
                (int)(sx0 + spanx*k), (int)(sy0 + spany*k),
                (int)(sx0 + spanx*(k+1)), (int)(sy0 + spany*(k+1)));
            vis |= cell;
            sink += cell;
        }
        if (sink == 0x7fffffff) vis ^= 1;   /* never true; keeps sink live */
    }
    trace_emit(frame, id, 1, vis, l0, 0,0, trace);
    if (!vis) { *lod = -1; return 0; }

    float px;
    projected_pixels(o->r*2.0f, l0, &px);
    int lv = pick_hyst(px, j->lod_state[id]);
    j->lod_state[id] = (int8_t)lv;
    trace_emit(frame, id, 2, lv, px, 0,0, trace);

    /* boundary band bookkeeping for K: an object whose decision sits within
       BAND_REL of a flip boundary is one a 1-ulp reorder could flip */
    for (int pi = 0; pi < 6; pi++) {
        float rr = fabsf(j->pl[pi].nx)*b.hx + fabsf(j->pl[pi].ny)*b.hy
                 + fabsf(j->pl[pi].nz)*b.hz;
        float dd = plane_dist(&j->pl[pi], b.cx,b.cy,b.cz, forder);
        if (rr > 0.0f && fabsf(dd + rr) < BAND_REL * rr) { (*near_plane)++; break; }
    }
    if (fabsf(px - LOD_TH0) < BAND_REL * LOD_TH0 ||
        fabsf(px - LOD_TH1) < BAND_REL * LOD_TH1)
        (*near_lod)++;

    *lod = lv;
    return 1;
}

/* ---------------- visible set hash ---------------- */
static uint64_t fnv1a(const uint32_t* a, int n) {
    uint64_t h = 1469598103934665603ULL;
    for (int i = 0; i < n; i++) {
        uint32_t v = a[i];
        for (int b = 0; b < 4; b++) {
            h ^= (v >> (8*b)) & 0xff;
            h *= 1099511628211ULL;
        }
    }
    return h;
}

static int cmp_u32(const void* a, const void* b) {
    uint32_t x = *(const uint32_t*)a, y = *(const uint32_t*)b;
    return (x > y) - (x < y);
}

/* record the consumed visible set as a per-frame bitmap (for exact set diff) */
static void record_bits(int f, const uint32_t* vis, int nvis) {
    memset(frame_bits[f], 0, sizeof(frame_bits[f]));
    for (int i = 0; i < nvis; i++)
        frame_bits[f][vis[i] >> 3] |= (uint8_t)(1u << (vis[i] & 7));
}

/* ---------------- sharded worker pool (persistent, barrier synced) ---------------- */
static pthread_t worker_threads[MAX_WORKERS];
static int n_workers;
static int stop_workers;
static pthread_barrier_t pool_barrier;     /* n_workers + main */
static pthread_mutex_t gen_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t gen_cv = PTHREAD_COND_INITIALIZER;
static volatile long pool_gen;             /* bumped by main per frame */

/* per-frame shared work descriptor */
static Job* g_job;
static QFrame* g_qf;
static int g_shard_lo[MAX_WORKERS], g_shard_hi[MAX_WORKERS];

static void* worker_main(void* arg) {
    long wid = (long)arg;
    long seen = 0;
    for (;;) {
        pthread_mutex_lock(&gen_mtx);
        while (pool_gen == seen && !stop_workers)
            pthread_cond_wait(&gen_cv, &gen_mtx);
        if (stop_workers) { pthread_mutex_unlock(&gen_mtx); return NULL; }
        seen = pool_gen;
        pthread_mutex_unlock(&gen_mtx);

        Job* j = g_job;
        QFrame* qf = g_qf;
        int lo = g_shard_lo[wid], hi = g_shard_hi[wid];
        int np = 0, nl = 0;
        for (int id = lo; id < hi; id++) {
            int lod;
            int v = cull_one(j->frame, id, &j->cam, j,
                             j->forder, j->trace, &lod, &np, &nl);
            qf->res[id] = (int8_t)v;
            qf->lod[id] = (int8_t)lod;
        }
        /* single rendezvous: main returns from pool_join once all shards land */
        pthread_barrier_wait(&pool_barrier);
    }
}

static void pool_start(int workers) {
    n_workers = workers;
    stop_workers = 0; pool_gen = 0;
    pthread_barrier_init(&pool_barrier, NULL, (unsigned)(n_workers + 1));
    for (long i = 0; i < n_workers; i++)
        pthread_create(&worker_threads[i], NULL, worker_main, (void*)i);
}
static void pool_stop(void) {
    pthread_mutex_lock(&gen_mtx);
    stop_workers = 1;
    pthread_cond_broadcast(&gen_cv);
    pthread_mutex_unlock(&gen_mtx);
    for (int i = 0; i < n_workers; i++) pthread_join(worker_threads[i], NULL);
    pthread_barrier_destroy(&pool_barrier);
}

/* assign contiguous object-id shards and kick the pool */
static void pool_dispatch(Job* j, QFrame* qf) {
    int chunk = (n_obj + n_workers - 1) / n_workers;
    for (int w = 0; w < n_workers; w++) {
        g_shard_lo[w] = w * chunk;
        g_shard_hi[w] = (w + 1) * chunk < n_obj ? (w + 1) * chunk : n_obj;
    }
    g_job = j; g_qf = qf;
    qf->ready = 0; qf->frame = j->frame; qf->n_vis = 0; qf->n_late = 0;
    pthread_mutex_lock(&gen_mtx);
    pool_gen++;
    pthread_cond_broadcast(&gen_cv);
    pthread_mutex_unlock(&gen_mtx);
}
static void pool_join(void) {
    pthread_barrier_wait(&pool_barrier);   /* all shards finished their writes */
    __atomic_store_n(&g_qf->ready, 1, __ATOMIC_RELEASE);
}

/* ---------------- timing ---------------- */
static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec*1000000000LL + ts.tv_nsec;
}

/* ---------------- scene init ---------------- */
static void scene_init(void) {
    rng_state = 0x123456789abcdef0ULL;
    n_obj = 2048;
    n_occ = 64;
    for (int i = 0; i < n_obj; i++) {
        float z = rng_f(-40.0f, 40.0f);
        float ang = rng_f(0.0f, 6.2832f);
        float rad = rng_f(2.0f, 28.0f);
        objs[i].x = rad * cosf(ang);
        objs[i].y = rng_f(-6.0f, 6.0f);
        objs[i].z = z + rad * sinf(ang) * 0.3f;
        objs[i].r = rng_f(0.3f, 1.4f);
    }
    for (int i = 0; i < n_occ; i++) {
        occs[i].x = rng_f(-12.0f, 12.0f);
        occs[i].y = rng_f(-4.0f, 4.0f);
        occs[i].z = rng_f(-18.0f, 18.0f);
        occs[i].r = rng_f(1.5f, 3.5f);
    }
}

/* per-frame object motion: deterministic, frame-seeded */
static void scene_step(int frame) {
    rng_state = 0xabcdef0123456789ULL ^ (uint64_t)frame*0x9e3779b97f4a7c15ULL;
    for (int i = 0; i < n_obj; i++) {
        objs[i].x += rng_f(-0.05f, 0.05f);
        objs[i].y += rng_f(-0.03f, 0.03f);
        objs[i].z += rng_f(-0.05f, 0.05f);
    }
}

/* ---------------- modes ---------------- */
static int g_frames, g_forder, g_trace, g_workers;
static int g_jitter;              /* per-query completion jitter, us */
static int g_dist;                /* 0 uniform, 1 long-tail exponential */
static int g_budget_us;           /* frame deadline window, us */
static int g_seed;                /* jitter seed (different run = different timing) */
static const char* g_mode;
#define QRING_POW 6               /* 64 buffered frames */
#define QRING_MASK ((1 << QRING_POW) - 1)

/* hash of the visible set actually consumed for each frame */
static uint64_t frame_hash[MAX_FRAMES];
static int frame_nvis[MAX_FRAMES];
static int frame_late[MAX_FRAMES];          /* objects read stale, raw only */
static double frame_main_ms[MAX_FRAMES];     /* main-thread frame time */
static double frame_cull_ms[MAX_FRAMES];     /* cull-only cost */
static double frame_lat_ms[MAX_FRAMES];      /* enqueue->consume, async only */
static long g_near_plane, g_near_lod;
static long g_total_late, g_total_overrun;

static void run_sync(void) {
    static Job jb;                 /* too large for the stack */
    static uint32_t vis[MAX_VISIBLE];
    for (int i = 0; i < n_obj; i++) jb.lod_state[i] = (int8_t)(N_LOD - 1);
    for (int f = 0; f < g_frames; f++) {
        scene_step(f);
        Cam c; camera_at(f, &c);
        Plane pl[6]; frustum_planes(&c, pl);

        uint64_t t0 = now_ns();
        render_depth(&c, f);
        jb.frame = f; jb.cam = c; memcpy(jb.pl, pl, sizeof(pl));
        hzb_build_into(&jb);
        int nvis = 0, np = 0, nl = 0;
        for (int id = 0; id < n_obj; id++) {
            int lod;
            if (cull_one(f, id, &c, &jb, g_forder, g_trace,
                         &lod, &np, &nl))
                vis[nvis++] = (uint32_t)id;
        }
        qsort(vis, nvis, sizeof(uint32_t), cmp_u32);
        uint64_t t1 = now_ns();
        frame_main_ms[f] = (t1-t0)/1e6;
        frame_cull_ms[f] = frame_main_ms[f];
        frame_hash[f] = fnv1a(vis, nvis);
        frame_nvis[f] = nvis;
        record_bits(f, vis, nvis);
        g_near_plane += np; g_near_lod += nl;
    }
}

/* deterministic per-object completion time (us) for frame f, object id.
   The seed shifts the whole timing surface; the math is otherwise fixed.
   g_dist=0 uniform in [0,jitter]; g_dist=1 long-tail (mean ~ jitter/2 but
   unbounded, modeling real GPU completion jitter rather than a hard cap). */
static uint32_t query_latency_us(int f, int id) {
    uint64_t h = 0x9e3779b97f4a7c15ULL;
    h ^= (uint64_t)(unsigned)f * 0xbf58476d1ce4e5b9ULL;
    h ^= (uint64_t)(unsigned)id * 0x94d049bb133111ebULL;
    h ^= (uint64_t)(unsigned)g_seed * 0x3141592653589793ULL;
    h ^= h >> 27; h *= 0x94d049bb133111ebULL; h ^= h >> 31;
    uint32_t u = (uint32_t)(h % 1000000u);          /* 0..999999 */
    if (g_dist == 0)
        return (uint32_t)((uint64_t)u * (unsigned)g_jitter / 1000000u);
    /* long tail: -ln(1-p) * mean, mean = jitter/2, cap at 8x for storage */
    double p = (u + 1) / 1000001.0;                 /* avoid log(0) */
    double mean = (double)g_jitter * 0.5;
    double lat = -log(1.0 - p) * mean;
    double capv = (double)g_jitter * 8.0;
    if (lat > capv) lat = capv;
    return (uint32_t)lat;
}

static void run_async(void) {
    int sorted = (strcmp(g_mode, "async-sorted") == 0);
    static Job job;                          /* single in-flight snapshot */
    static QFrame qring[1 << QRING_POW];     /* frame-keyed result cache */
    for (int i = 0; i < n_obj; i++) job.lod_state[i] = (int8_t)(N_LOD - 1);

    /* last consumed per-object answer, for raw stale fallback */
    static int8_t last_res[MAX_OBJ];
    for (int i = 0; i < n_obj; i++) last_res[i] = 0;

    pool_start(g_workers);
    g_total_late = 0; g_total_overrun = 0;
    g_near_plane = 0; g_near_lod = 0;

    for (int f = 0; f < g_frames; f++) {
        scene_step(f);
        Cam c; camera_at(f, &c);
        Plane pl[6]; frustum_planes(&c, pl);

        uint64_t t0 = now_ns();
        render_depth(&c, f);
        job.frame = f; job.cam = c; memcpy(job.pl, pl, sizeof(pl));
        hzb_build_into(&job);

        QFrame* qf = &qring[f & QRING_MASK];
        memset(qf, 0, sizeof(*qf));
        pool_dispatch(&job, qf);
        uint64_t dispatch_ns = now_ns();
        pool_join();
        uint64_t done_ns = now_ns();
        frame_cull_ms[f] = (done_ns - dispatch_ns) / 1e6;

        /* the frame deadline: budget measured from dispatch */
        int n_late = 0, n_overrun = 0;
        uint64_t budget_ns = (uint64_t)g_budget_us * 1000ULL;
        if (sorted) {
            /* wait (simulate) until the slowest in-time-or-late query lands;
               overrun = how far the slowest query exceeds the deadline */
            uint32_t worst = 0;
            for (int id = 0; id < n_obj; id++) {
                uint32_t lat = query_latency_us(f, id);
                if (lat > worst) worst = lat;
            }
            if ((uint64_t)worst * 1000ULL > budget_ns)
                n_overrun = (int)(((uint64_t)worst * 1000ULL - budget_ns) / 1000ULL);
            g_total_overrun += n_overrun;
            frame_lat_ms[f] = worst / 1000.0;
        } else {
            /* raw: at the deadline, any query not yet back is read stale */
            for (int id = 0; id < n_obj; id++) {
                if (query_latency_us(f, id) > (uint32_t)g_budget_us)
                    n_late++;
            }
            g_total_late += n_late;
            frame_lat_ms[f] = g_budget_us / 1000.0;
        }

        /* build the actually-consumed visible set */
        static uint32_t vis[MAX_VISIBLE];
        static uint32_t qlat[MAX_OBJ];
        int nvis = 0;
        for (int id = 0; id < n_obj; id++)
            qlat[id] = query_latency_us(f, id);
        if (sorted) {
            for (int id = 0; id < n_obj; id++)
                last_res[id] = qf->res[id];
            for (int id = 0; id < n_obj; id++)
                if (qf->res[id]) vis[nvis++] = (uint32_t)id;
        } else {
            for (int id = 0; id < n_obj; id++) {
                int v;
                if (qlat[id] > (uint32_t)g_budget_us)
                    v = last_res[id];                 /* stale previous-frame answer */
                else {
                    v = qf->res[id];
                    last_res[id] = qf->res[id];
                }
                if (v) vis[nvis++] = (uint32_t)id;
            }
        }
        qsort(vis, nvis, sizeof(uint32_t), cmp_u32);
        uint64_t t1 = now_ns();
        frame_main_ms[f] = (t1 - t0) / 1e6 + (sorted ? n_overrun / 1000.0 : 0.0);
        frame_hash[f] = fnv1a(vis, nvis);
        frame_nvis[f] = nvis;
        frame_late[f] = n_late;
        record_bits(f, vis, nvis);
        qf->n_vis = nvis; qf->n_late = n_late;
    }
    pool_stop();
}

/* ---------------- stats helpers ---------------- */
static int cmp_double(const void* a, const void* b) {
    double x = *(const double*)a, y = *(const double*)b;
    return (x > y) - (x < y);
}
static double median(double* a, int n) {
    qsort(a, n, sizeof(double), cmp_double);
    return a[n/2];
}
static double pct95(double* a, int n) {
    qsort(a, n, sizeof(double), cmp_double);
    return a[(int)(n*0.95)];
}

/* ---------------- main ---------------- */
int main(int argc, char** argv) {
    g_frames = 600; g_forder = 0; g_trace = TRACE_NONE;
    g_workers = 4; g_heavy = 1; g_jitter = 2000; g_budget_us = 2000; g_seed = 1;
    g_ulp = 0.0f;
    g_mode = "sync";
    const char* out_hash = NULL;
    const char* out_bits = NULL;
    const char* out_times = NULL;
    int run_id = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--frames") && i+1 < argc) g_frames = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--forder") && i+1 < argc) g_forder = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--trace") && i+1 < argc) g_trace = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--workers") && i+1 < argc) g_workers = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--heavy") && i+1 < argc) g_heavy = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--ulp") && i+1 < argc) g_ulp = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--jitter") && i+1 < argc) g_jitter = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--budget") && i+1 < argc) g_budget_us = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--seed") && i+1 < argc) g_seed = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dist") && i+1 < argc) g_dist = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--mode") && i+1 < argc) g_mode = argv[++i];
        else if (!strcmp(argv[i], "--hash-out") && i+1 < argc) out_hash = argv[++i];
        else if (!strcmp(argv[i], "--bits-out") && i+1 < argc) out_bits = argv[++i];
        else if (!strcmp(argv[i], "--times-out") && i+1 < argc) out_times = argv[++i];
        else if (!strcmp(argv[i], "--run") && i+1 < argc) run_id = atoi(argv[++i]);
    }
    if (g_frames > MAX_FRAMES) g_frames = MAX_FRAMES;

    trace_cap = TRACE_SLOTS;
    trace_buf = (TraceRec*)calloc(trace_cap, sizeof(TraceRec));

    scene_init();
    uint64_t wall0 = now_ns();
    if (!strcmp(g_mode, "sync")) run_sync();
    else run_async();
    uint64_t wall1 = now_ns();

    double main_copy[MAX_FRAMES], cull_copy[MAX_FRAMES], lat_copy[MAX_FRAMES];
    memcpy(main_copy, frame_main_ms, g_frames*sizeof(double));
    memcpy(cull_copy, frame_cull_ms, g_frames*sizeof(double));
    memcpy(lat_copy, frame_lat_ms, g_frames*sizeof(double));

    printf("MODE=%s\n", g_mode);
    printf("RUN=%d\n", run_id);
    printf("FRAMES=%d\n", g_frames);
    printf("OBJECTS=%d\n", n_obj);
    printf("FORDER=%d\n", g_forder);
    printf("TRACE=%d\n", g_trace);
    printf("WORKERS=%d\n", g_workers);
    printf("HEAVY=%d\n", g_heavy);
    printf("ULP=%g\n", g_ulp);
    printf("JITTER_US=%d\n", g_jitter);
    printf("BUDGET_US=%d\n", g_budget_us);
    printf("SEED=%d\n", g_seed);
    printf("MAIN_MED_MS=%.4f\n", median(main_copy, g_frames));
    printf("MAIN_P95_MS=%.4f\n", pct95(main_copy, g_frames));
    printf("CULL_MED_MS=%.4f\n", median(cull_copy, g_frames));
    printf("CULL_P95_MS=%.4f\n", pct95(cull_copy, g_frames));
    if (strncmp(g_mode, "async", 5) == 0) {
        printf("LAT_MED_MS=%.4f\n", median(lat_copy, g_frames));
        printf("LAT_P95_MS=%.4f\n", pct95(lat_copy, g_frames));
        printf("LATE_TOTAL=%ld\n", g_total_late);
        printf("OVERRUN_TOTAL_US=%ld\n", g_total_overrun);
        printf("CACHE_BYTES=%ld\n", (long)(1 << QRING_POW) * (long)sizeof(QFrame));
        printf("JOB_BYTES=%ld\n", (long)sizeof(Job));
    }
    printf("WALL_MS=%.3f\n", (wall1-wall0)/1e6);
    printf("NEAR_PLANE_TOTAL=%ld\n", g_near_plane);
    printf("NEAR_LOD_TOTAL=%ld\n", g_near_lod);
    printf("TRACE_RECORDS=%ld\n", trace_count);
    printf("TRACE_BYTES=%ld\n", trace_count*(long)sizeof(TraceRec));

    if (out_hash) {
        FILE* fp = fopen(out_hash, "wb");
        fwrite(frame_hash, sizeof(uint64_t), g_frames, fp);
        fwrite(frame_nvis, sizeof(int), g_frames, fp);
        fclose(fp);
    }
    if (out_bits) {
        FILE* fp = fopen(out_bits, "wb");
        fwrite(frame_bits, sizeof(frame_bits[0]), g_frames, fp);
        fwrite(frame_late, sizeof(int), g_frames, fp);
        fclose(fp);
    }
    if (out_times) {
        FILE* fp = fopen(out_times, "wb");
        fwrite(frame_main_ms, sizeof(double), g_frames, fp);
        fwrite(frame_cull_ms, sizeof(double), g_frames, fp);
        fwrite(frame_lat_ms, sizeof(double), g_frames, fp);
        fclose(fp);
    }
    free(trace_buf);
    return 0;
}
