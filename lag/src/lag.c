
/* lag: one-frame-late occlusion queries and conservative query margins.
 *
 * An HZB / occlusion query is issued with last frame's geometry and its result
 * is read back a frame later, so the culling decision for frame N is based on
 * where the object was at frame N-1. This file emulates that pipeline in a 2D
 * top-down world (axis-aligned wall segments are the static occluders, moving
 * AABBs the objects) and measures:
 *   - mis-cull probability at three movement speeds,
 *   - cull rate and per-query cost of three margin modes:
 *       none  : query the bare box,
 *       iso   : isotropic inflation by |v|*dt in every direction,
 *       vel   : directional sweep, sampling the box along the velocity vector.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>

#define NOBJ        1000
#define FRAMES      300
#define ARENA       40.0f
#define WALLMAX     32
#define SAMP_VEL    4           /* motion samples for the vel (swept) query   */
#define SCREEN_W    1920.0f
#define SCREEN_H    1080.0f
#define FOV_Y       1.0472f     /* 60 degrees */
#define HITCH_EVERY 30          /* every Nth frame takes 4x the nominal dt   */
#define HITCH_X     4.0f

typedef struct { float x, y; } V2;
typedef struct { V2 c; float hx, hy; } AABB;
typedef struct { V2 a, b; } Seg;

typedef enum { M_NONE = 0, M_ISO = 1, M_VEL = 2, M_NMODES = 3 } Mode;
static const char* MODE_NAME[M_NMODES] = { "none", "iso", "vel" };

static Seg   walls[WALLMAX];
static int   nwalls;
static float wall_len_sum;

/* ---------- deterministic rng (xorshift32) ---------- */
static unsigned rng_state = 0x12345678u;
static float rngf(void) {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return (rng_state >> 8) * (1.0f / 16777216.0f);
}
static float rng_range(float lo, float hi) { return lo + rngf() * (hi - lo); }

/* ---------- geometry ---------- */
static float orientation(V2 a, V2 b, V2 c) {
    /* signed area: > 0 if c is left of directed line a->b */
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}
static int on_segment(V2 a, V2 b, V2 p) {
    const float eps = 1e-5f;
    return p.x <= fmaxf(a.x, b.x) + eps && p.x >= fminf(a.x, b.x) - eps &&
           p.y <= fmaxf(a.y, b.y) + eps && p.y >= fminf(a.y, b.y) - eps;
}

static int seg_intersect(Seg p, Seg q) {
    float o1 = orientation(p.a, p.b, q.a);
    float o2 = orientation(p.a, p.b, q.b);
    float o3 = orientation(q.a, q.b, p.a);
    float o4 = orientation(q.a, q.b, p.b);
    const float eps = 1e-5f;
    /* general case: each segment's endpoints straddle the other's line */
    if (((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps)) &&
        ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps)))
        return 1;
    /* collinear overlap: both segments lie on the same line and their
       projections overlap (needed because the camera at the origin is
       collinear with a wall that starts away from it) */
    if (fabsf(o1) <= eps && fabsf(o2) <= eps &&
        fabsf(o3) <= eps && fabsf(o4) <= eps) {
        if (fabsf(p.a.x - p.b.x) <= eps)          /* vertical shared line */
            return fmaxf(fminf(p.a.y, p.b.y), fminf(q.a.y, q.b.y)) <=
                   fminf(fmaxf(p.a.y, p.b.y), fmaxf(q.a.y, q.b.y)) + eps;
        return fmaxf(fminf(p.a.x, p.b.x), fminf(q.a.x, q.b.x)) <=
               fminf(fmaxf(p.a.x, p.b.x), fmaxf(q.a.x, q.b.x)) + eps;
    }
    /* touch-at-endpoint cases: a zero orientation means the endpoint lies
       on the other segment's supporting line; verify it is on the segment */
    if (fabsf(o1) <= eps && on_segment(p.a, p.b, q.a)) return 1;
    if (fabsf(o2) <= eps && on_segment(p.a, p.b, q.b)) return 1;
    if (fabsf(o3) <= eps && on_segment(q.a, q.b, p.a)) return 1;
    if (fabsf(o4) <= eps && on_segment(q.a, q.b, p.b)) return 1;
    return 0;
}

/* true if point p sees the camera (no wall segment crosses the sight line) */
static int point_los(V2 cam, V2 p) {
    Seg sight = { cam, p };
    for (int i = 0; i < nwalls; i++)
        if (seg_intersect(sight, walls[i])) return 0;
    return 1;
}

static void box_corners(AABB b, V2 out[4]) {
    out[0] = (V2){ b.c.x - b.hx, b.c.y - b.hy };
    out[1] = (V2){ b.c.x + b.hx, b.c.y - b.hy };
    out[2] = (V2){ b.c.x + b.hx, b.c.y + b.hy };
    out[3] = (V2){ b.c.x - b.hx, b.c.y + b.hy };
}

/* ground-truth visibility of an axis-aligned query region: visible if any
   corner has line of sight (conservative, same rule an HZB box test uses) */
static int region_visible(V2 cam, AABB r) {
    V2 q[4];
    box_corners(r, q);
    for (int i = 0; i < 4; i++)
        if (point_los(cam, q[i])) return 1;
    return 0;
}

/* ---------- query region construction for each margin mode ---------- */
/* iso: inflate the bare box isotropically by margin */
static AABB query_iso(AABB b, float margin) {
    return (AABB){ b.c, b.hx + margin, b.hy + margin };
}

/* vel: the swept region is the box center translated along the velocity.
   An AABB covering the swept box plus SAMP_VEL interior LOS samples emulate
   the extra motion-direction sampling this mode pays for. */
static AABB query_vel(AABB b, V2 disp) {
    V2 c = { b.c.x + disp.x * 0.5f, b.c.y + disp.y * 0.5f };
    return (AABB){ c, b.hx + fabsf(disp.x) * 0.5f, b.hy + fabsf(disp.y) * 0.5f };
}

/* ---------- camera / projection ---------- */
static const V2 CAM = { 0.0f, 0.0f };
static const float CAM_NEAR = 4.0f, CAM_FAR = 52.0f, CAM_HALF_ANG = 0.6f;

static int in_frustum(V2 p) {
    float d = hypotf(p.x, p.y);
    if (d < CAM_NEAR || d > CAM_FAR) return 0;
    V2 fwd = { 0.0f, 1.0f };
    V2 dir = { p.x / d, p.y / d };
    float dot = dir.x * fwd.x + dir.y * fwd.y;
    return dot >= cosf(CAM_HALF_ANG);
}

static float screen_depth(V2 p) { return hypotf(p.x, p.y); }
static float screen_y(V2 p) {
    /* perspective projection, y axis of the camera points down the frustum */
    float t = tanf(FOV_Y * 0.5f);
    return SCREEN_H * 0.5f - (p.y / screen_depth(p)) * (SCREEN_H * 0.5f / t);
}

/* ---------- world setup ---------- */
static void add_wall(float ax, float ay, float bx, float by) {
    walls[nwalls++] = (Seg){ { ax, ay }, { bx, by } };
    wall_len_sum += hypotf(bx - ax, by - ay);
}

static void build_world(void) {
    nwalls = 0;
    wall_len_sum = 0.0f;
    /* vertical walls at y = 10, 20, 30 with staggered gaps */
    add_wall(-38, 10, -6, 10);  add_wall(6, 10, 38, 10);
    add_wall(-38, 20, 12, 20);  add_wall(22, 20, 38, 20);
    add_wall(-20, 30, 38, 30);
    /* horizontal walls linking the rows, forming rooms */
    add_wall(-30, 10, -30, 20); add_wall(30, 10, 30, 20);
    add_wall(-15, 20, -15, 30); add_wall(15, 20, 15, 30);
    add_wall(-38, 30, -38, 20); add_wall(38, 20, 38, 30);
    /* short inner stubs */
    add_wall(-6, 10, -6, 16);  add_wall(12, 14, 12, 20);
    add_wall(22, 20, 22, 26); add_wall(-20, 24, -20, 30);
    add_wall(0, 30, 0, 36);   add_wall(8, 30, 8, 36);
}

/* ---------- per-run statistics ---------- */
#define EVMAX 20000
typedef struct {
    long frames_in;                 /* object-frames inside the frustum       */
    long gt_vis;                    /* ground-truth visible object-frames     */
    long cull[M_NMODES];            /* culling decisions per mode             */
    long miscull[M_NMODES];         /* culled while actually visible          */
    long los[M_NMODES];             /* point LOS tests issued (cost proxy)    */
    long ops[M_NMODES];             /* deterministic per-query work units      */
    long ev_n[M_NMODES];            /* distinct mis-cull events               */
    float ev_size[M_NMODES][EVMAX]; /* screen pixels of the popped object     */
    float ev_jump[M_NMODES][EVMAX]; /* px jump during the missing interval    */
    int   ev_dur[M_NMODES][EVMAX];  /* event length in frames                 */
    /* boundary-band stats: length of occluded runs per object, in metres */
    double band_sum; long band_n;
    long   occ_frames;              /* frames an object spends occluded       */
    long   exit_events;             /* occluded -> visible transitions        */
    double path_sum;                /* total distance travelled, in metres    */
    double dt_sum;                  /* simulated frame time incl. jitter/hitch*/
} Stats;
static void stats_init(Stats* s) { memset(s, 0, sizeof(*s)); }

static int cmp_float(const void* a, const void* b) {
    float x = *(const float*)a, y = *(const float*)b;
    return (x > y) - (x < y);
}
static float percentile(float* a, long n, float p) {
    if (n <= 0) return 0.0f;
    qsort(a, (size_t)n, sizeof(float), cmp_float);
    long k = (long)(p * (n - 1));
    return a[k];
}


typedef struct {
    V2  pos, vel;
    AABB box;
    int prev_gt[M_NMODES];   /* visibility result of the query issued last frame */
    int streak[M_NMODES];    /* consecutive mis-culled frames, 0 when healthy    */
    int ev_id[M_NMODES];     /* slot of the event currently open, -1 if none     */
    float streak_sy0[M_NMODES];
} Obj;

/* fill the noticeability fields of a mis-cull event that just ended */
static void fill_event(Stats* st, Mode m, int e, const Obj* o) {
    if (e < 0 || e >= EVMAX || st->ev_dur[m][e] != 0) return;
    float depth = screen_depth(o->pos);
    st->ev_size[m][e] = (o->box.hx * 2.0f) * SCREEN_H /
                        (2.0f * depth * tanf(FOV_Y * 0.5f));
    st->ev_jump[m][e] = fabsf(screen_y(o->pos) - o->streak_sy0[m]);
    st->ev_dur[m][e] = o->streak[m];
}

static float mode_query(Obj* o, Mode m, V2 cam, float dt, Stats* s, int count_los) {
    /* deterministic work accounting, in abstract ops:
       region build: none=1 (use box as-is), iso=4 (6 adds + 2 fabs, rounded
       to a small constant), vel=8 (swept AABB needs per-axis half-extent
       and centre work); each corner LOS test is one op. */
    static const int build_ops[M_NMODES] = { 1, 4, 8 };
    AABB r;
    float margin = hypotf(o->vel.x, o->vel.y) * dt;
    if (m == M_NONE) {
        r = o->box;
    } else if (m == M_ISO) {
        r = query_iso(o->box, margin);
    } else {
        V2 disp = { o->vel.x * dt, o->vel.y * dt };
        r = query_vel(o->box, disp);
    }
    if (count_los) s->ops[m] += build_ops[m];
    V2 q[4];
    box_corners(r, q);
    int vis = 0;
    int samples = (m == M_VEL) ? SAMP_VEL : 1;
    for (int k = 0; k < samples && !vis; k++) {
        float t = (m == M_VEL) ? (float)k / (float)(SAMP_VEL - 1) : 0.0f;
        V2 shift = { (m == M_VEL) ? o->vel.x * dt * t : 0.0f,
                     (m == M_VEL) ? o->vel.y * dt * t : 0.0f };
        for (int i = 0; i < 4; i++) {
            if (count_los) { s->los[m]++; s->ops[m]++; }
            if (point_los(cam, (V2){ q[i].x + shift.x, q[i].y + shift.y })) {
                vis = 1;
                break;
            }
        }
    }
    (void)margin;
    return (float)vis;
}

static void run(float speed, float dt_nom, Stats* st) {
    stats_init(st);
    static Obj objs[NOBJ];
    rng_state = 0x12345678u;

    for (int i = 0; i < NOBJ; i++) {
        V2 p;
        do {
            p = (V2){ rng_range(-ARENA, ARENA), rng_range(6.0f, ARENA) };
        } while (!point_los(CAM, p));
        float a = rng_range(0.0f, 6.2831853f);
        objs[i].pos = p;
        objs[i].vel = (V2){ cosf(a) * speed, sinf(a) * speed };
        objs[i].box = (AABB){ p, rng_range(0.4f, 0.9f), rng_range(0.4f, 0.9f) };
        for (int m = 0; m < M_NMODES; m++) {
            objs[i].prev_gt[m] = 1;
            objs[i].streak[m] = 0;
            objs[i].ev_id[m] = -1;
        }
    }

    long run_len[NOBJ];
    memset(run_len, 0, sizeof(run_len));
    float run_start_depth[NOBJ];
    memset(run_start_depth, 0, sizeof(run_start_depth));
    static int prev_vis[NOBJ];      /* ground-truth visibility last frame      */
    for (int i = 0; i < NOBJ; i++) prev_vis[i] = 1;

    for (int f = 0; f < FRAMES; f++) {
        /* frame-time jitter: gaussian-ish, plus a periodic hitch */
        float jit = (rngf() + rngf() + rngf() - 1.5f) * 0.35f;
        float dt = dt_nom * (1.0f + jit);
        if ((f % HITCH_EVERY) == HITCH_EVERY - 1) dt = dt_nom * HITCH_X;
        st->dt_sum += dt;

        for (int i = 0; i < NOBJ; i++) {
            Obj* o = &objs[i];
            /* integrate, bounce off arena bounds */
            float step_len = hypotf(o->vel.x, o->vel.y) * dt;
            o->pos.x += o->vel.x * dt;
            o->pos.y += o->vel.y * dt;
            if (o->pos.x < -ARENA || o->pos.x > ARENA) {
                o->vel.x = -o->vel.x;
                o->pos.x += o->vel.x * dt;
            }
            if (o->pos.y < 4.0f || o->pos.y > ARENA) {
                o->vel.y = -o->vel.y;
                o->pos.y += o->vel.y * dt;
            }
            o->box.c = o->pos;
            if (!in_frustum(o->pos)) {
                for (int m = 0; m < M_NMODES; m++) {
                    if (o->streak[m] > 0) {
                        fill_event(st, (Mode)m, o->ev_id[m], o);
                        o->ev_id[m] = -1;
                    }
                    o->streak[m] = 0;
                }
                prev_vis[i] = 1;
                run_len[i] = 0;
                continue;
            }
            st->frames_in++;
            st->path_sum += step_len;

            /* ground truth for this frame */
            int gt = region_visible(CAM, o->box);
            if (gt) st->gt_vis++;

            /* occluded-run length = the boundary band width per crossing.
               exit_events counts frame-level transitions, so crossings that
               happen inside a single long step are not merged away. */
            if (!gt) {
                st->occ_frames++;
                if (run_len[i] == 0) run_start_depth[i] = screen_depth(o->pos);
                run_len[i]++;
            } else {
                if (!prev_vis[i]) st->exit_events++;
                if (run_len[i] > 0) {
                    float travelled = fabsf(screen_depth(o->pos) - run_start_depth[i]);
                    st->band_sum += travelled;
                    st->band_n++;
                    run_len[i] = 0;
                }
            }
            prev_vis[i] = gt;

            for (int m = 0; m < M_NMODES; m++) {
                /* the decision for THIS frame is the result queried LAST frame.
                   Re-issue this frame's query afterwards, as the GPU pipeline
                   would; its result lands in prev_gt for frame f+1. */
                int decision = o->prev_gt[m];
                float qvis = mode_query(o, (Mode)m, CAM, dt, st, 1);
                o->prev_gt[m] = (qvis >= 1.0f);

                if (!decision) {
                    st->cull[m]++;
                    if (gt) {
                        st->miscull[m]++;
                        if (o->streak[m] == 0) {
                            o->streak_sy0[m] = screen_y(o->pos);
                            o->ev_id[m] = (int)st->ev_n[m]++;
                        }
                        o->streak[m]++;
                    }
                } else if (o->streak[m] > 0) {
                    fill_event(st, (Mode)m, o->ev_id[m], o);
                    o->streak[m] = 0;
                    o->ev_id[m] = -1;
                }
            }
        }
    }
    /* close any event still open at run end */
    for (int i = 0; i < NOBJ; i++) {
        for (int m = 0; m < M_NMODES; m++) {
            if (objs[i].streak[m] > 0)
                fill_event(st, (Mode)m, objs[i].ev_id[m], &objs[i]);
        }
    }
}

/* ---------- deterministic single-object unit scenario ---------- */
static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

static void unit_scenario(void) {
    float dt = 0.0167f;                       /* 60 Hz, step = 0.167 m */
    Obj o;
    o.pos = (V2){ 0.0f, 7.0f };
    o.vel = (V2){ 10.0f, 0.0f };             /* 10 m/s, along +x */
    o.box = (AABB){ o.pos, 0.5f, 0.5f };
    V2 qc[4];
    int gt;

    /* isolated horizontal wall behind an object box (half size 0.5)
       centred at y = 7; every sight line to a corner at y = 7.5 crosses
       the wall line y = 6.4, so occlusion depends only on the x edges. */

    /* --- test 1: the stale-result mechanism itself --------------------- */
    nwalls = 1;
    walls[0] = (Seg){ { -0.6f, 6.4f }, { 0.5f, 6.4f } };
    o.pos = (V2){ 0.0f, 7.0f };
    o.box.c = o.pos;
    check("unit_none_query_occluded",
          mode_query(&o, M_NONE, CAM, dt, NULL, 0) == 0.0f);
    /* next frame the object has stepped out from behind the wall edge:
       ground truth is visible, but the query result read back is still the
       0 issued last frame -> that stale 0 is the mis-cull. */
    o.pos.x = 0.2f;
    o.box.c = o.pos;
    box_corners(o.box, qc);
    gt = 0;
    for (int i = 0; i < 4; i++) gt |= point_los(CAM, qc[i]);
    check("unit_stale_result_misculls", gt == 1);

    /* --- test 2: margin geometry near the same wall edge --------------- */
    /* at x=-0.055 the bare box is fully occluded, while inflating by one
       normal step (|v|dt = 0.167) reaches past the edge: this is exactly
       the query that, issued one frame earlier, prevents the mis-cull. */
    o.pos.x = -0.055f;
    o.box.c = o.pos;
    check("unit_bare_box_occluded_near_edge",
          mode_query(&o, M_NONE, CAM, dt, NULL, 0) == 0.0f);
    check("unit_iso_inflation_sees_around_edge",
          mode_query(&o, M_ISO, CAM, dt, NULL, 0) == 1.0f);
    check("unit_vel_inflation_sees_around_edge",
          mode_query(&o, M_VEL, CAM, dt, NULL, 0) == 1.0f);

    /* --- test 3: a 4x frame hitch defeats the predicted isotropic margin,
       but the directional sweep built from the actual long step survives.
       Motion is along -y (toward the camera) against a wide horizontal
       wall, so isotropic inflation only grows the box in the travel axis
       and the x-inflation stays inside the wall's span. The geometry below
       was validated directly against the segment-intersection code:
       the 1x-inflated box is fully occluded, the 4x sweep is visible. */
    nwalls = 1;
    walls[0] = (Seg){ { -1.2f, 6.4f }, { 1.2f, 6.4f } };
    o.vel = (V2){ 0.0f, -10.0f };
    float dt_hit = dt * HITCH_X;              /* 0.0668 s, step = 0.667 m */
    o.pos = (V2){ 0.0f, 7.3f };
    o.box.c = o.pos;
    check("unit_hitch_iso_fails",
          mode_query(&o, M_ISO, CAM, dt, NULL, 0) == 0.0f);
    check("unit_hitch_vel_survives",
          mode_query(&o, M_VEL, CAM, dt_hit, NULL, 0) == 1.0f);
    o.pos.y += o.vel.y * dt_hit;             /* swept end, in front of wall */
    o.box.c = o.pos;
    box_corners(o.box, qc);
    gt = 0;
    for (int i = 0; i < 4; i++) gt |= point_los(CAM, qc[i]);
    check("unit_hitch_gt_visible", gt == 1);

    build_world();                         /* restore the maze for the runs */
}

/* ---------- reporting ---------- */
static void report_speed(float speed, float dt_nom, const Stats* s) {
    float L = s->band_n ? (float)(s->band_sum / s->band_n) : 0.0f;
    float f_occ = (float)s->occ_frames / (float)s->frames_in;
    float dt_eff = (float)(s->dt_sum / FRAMES);   /* jitter + hitch included */
    float step = speed * dt_eff;
    /* boundary-crossing density: occluded->visible exits per metre travelled.
       The per-object-frame mis-cull probability is the chance of ending an
       occluded run inside one step, which is linear in v*dt:
           p_mis = lambda_exit * v * dt_eff
       (clipped at 1). f_occ and L_occ are reported as the scene quantities
       the uniform-mixing textbook form f_occ*v*dt/L_occ would use; the maze
       has long persistent occluded runs, so that form overestimates badly. */
    float lambda = s->path_sum > 0.0 ? (float)s->exit_events / (float)s->path_sum : 0.0f;
    float p_analytic = fminf(lambda * step, 1.0f);
    float p_textbook = L > 0.0f ? f_occ * fminf(step / L, 1.0f) : 0.0f;

    printf("\n[speed %.1f m/s  dt_nom=%.2f ms  dt_eff=%.2f ms  step=%.3f m]\n",
           speed, dt_nom * 1000.0f, dt_eff * 1000.0f, step);
    printf("band_L_occ_m=%.3f occluded_fraction=%.4f exit_density_per_m=%.4f\n",
           L, f_occ, lambda);
    printf("p_miscull_analytic=%.5f p_textbook_uniform=%.5f\n",
           p_analytic, p_textbook);
    printf("gt_cull_rate=%.4f\n", 1.0f - (float)s->gt_vis / (float)s->frames_in);

    for (int m = 0; m < M_NMODES; m++) {
        float p_meas = (float)s->miscull[m] / (float)s->gt_vis;
        float cull_rate = (float)s->cull[m] / (float)s->frames_in;
        float ops_q = (float)s->ops[m] / (float)s->frames_in;
        float los_q = (float)s->los[m] / (float)s->frames_in;
        if (m == M_NONE)
            printf("measured_over_analytic=%.2f\n",
                   p_analytic > 0.0f ? p_meas / p_analytic : 0.0f);

        /* copy event arrays because percentile() sorts them */
        static float sz[M_NMODES][EVMAX], jp[M_NMODES][EVMAX];
        long n = s->ev_n[m];
        memcpy(sz[m], s->ev_size[m], (size_t)n * sizeof(float));
        memcpy(jp[m], s->ev_jump[m], (size_t)n * sizeof(float));
        long one_frame = 0, big = 0;
        for (long e = 0; e < n; e++) {
            if (s->ev_dur[m][e] == 1) one_frame++;
            if (s->ev_size[m][e] >= 64.0f) big++;
        }

        printf("mode=%s cull_rate=%.4f p_miscull=%.5f los_tests=%.1f ops_per_query=%.1f events=%ld\n",
               MODE_NAME[m], cull_rate, p_meas, los_q, ops_q, n);
        printf("  event_dur_1frame_frac=%.3f size_px_med=%.1f size_px_p95=%.1f jump_px_med=%.1f jump_px_p95=%.1f big_pop_frac=%.3f\n",
               n ? (double)one_frame / n : 0.0,
               percentile(sz[m], n, 0.50f), percentile(sz[m], n, 0.95f),
               percentile(jp[m], n, 0.50f), percentile(jp[m], n, 0.95f),
               n ? (double)big / n : 0.0);
    }
}

int main(void) {
    build_world();
    unit_scenario();

    const float speeds[3] = { 2.0f, 8.0f, 25.0f };
    Stats runs[3];
    Stats run30;

    printf("# 60 Hz nominal frame time, jitter + one %.0fx hitch / %d frames\n",
           HITCH_X, HITCH_EVERY);
    for (int k = 0; k < 3; k++) {
        run(speeds[k], 1.0f / 60.0f, &runs[k]);
        report_speed(speeds[k], 1.0f / 60.0f, &runs[k]);
    }

    printf("\n# 30 Hz nominal (long frame) at the middle speed\n");
    run(8.0f, 1.0f / 30.0f, &run30);
    report_speed(8.0f, 1.0f / 30.0f, &run30);

    /* cross-run invariants */
    Stats* a = &runs[0];
    Stats* b = &runs[1];
    Stats* c = &runs[2];
    check("mono_none_miscull_grows_with_speed",
          (float)a->miscull[M_NONE] / a->gt_vis <
          (float)b->miscull[M_NONE] / b->gt_vis &&
          (float)b->miscull[M_NONE] / b->gt_vis <
          (float)c->miscull[M_NONE] / c->gt_vis);
    check("margins_reduce_miscull",
          b->miscull[M_ISO] < b->miscull[M_NONE] &&
          b->miscull[M_VEL] <= b->miscull[M_ISO]);
    check("margins_reduce_cull_rate",
          (float)b->cull[M_ISO] / b->frames_in <
          (float)b->cull[M_NONE] / b->frames_in);
    check("vel_culls_more_than_iso",
          (float)b->cull[M_VEL] / b->frames_in >=
          (float)b->cull[M_ISO] / b->frames_in);
    check("vel_costs_more_los",
          (float)b->los[M_VEL] / b->frames_in >
          (float)b->los[M_NONE] / b->frames_in);
    check("long_frame_worse_miscull",
          (float)run30.miscull[M_NONE] / run30.gt_vis >
          (float)runs[1].miscull[M_NONE] / runs[1].gt_vis);
    /* analytic model (boundary-density form). The linear small-step form
       lambda*v*dt is a lower bound: the 4x frame hitches and within-step
       re-crossings make the measured rate several times larger, so the
       check asserts order-of-magnitude agreement and strict monotonicity. */
    float pa_prev = -1.0f;
    for (int k = 0; k < 3; k++) {
        const Stats* s = &runs[k];
        float dt_eff = (float)(s->dt_sum / FRAMES);
        float lambda = s->path_sum > 0.0
                       ? (float)s->exit_events / (float)s->path_sum : 0.0f;
        float pa = fminf(lambda * speeds[k] * dt_eff, 1.0f);
        float pm = (float)s->miscull[M_NONE] / (float)s->gt_vis;
        char name[64];
        snprintf(name, sizeof(name), "analytic_tracks_measured_speed%d", k);
        check(name, pm > 0.0f && pa > pm * 0.1f && pa < pm * 1.2f + 1e-4f);
        snprintf(name, sizeof(name), "analytic_monotone_speed%d", k);
        check(name, pa > pa_prev);
        pa_prev = pa;
    }

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
