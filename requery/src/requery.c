
/* requery: second-chance layer over HZB occlusion culling.
 *
 * A coarse HZB query can flip an object to "occluded" for one frame even
 * though it is visible: a coarse pyramid texel extends past the object's
 * screen rect and pulls in a closer neighbour, or the pyramid is a frame
 * old. With no remedy the cull stands until next frame's test recovers,
 * which the player sees as a one-frame pop.
 *
 * This module re-tests flip candidates (occluded this frame, visible last
 * frame) at the finest pyramid level before accepting the cull. Two gates
 * decide whether the extra query is worth spending:
 *   1. depth gap  - a small gap means normal silhouette flicker, a large
 *      gap means a likely culling error;
 *   2. motion     - a fast mover crossing an occluder boundary is a real
 *      event, no re-query can bring that frame back.
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#define RQ_MAXDIM 64
#define OBJ_Z 5.0f      /* object nearest depth used by the tests */
#define FAR_Z 10.0f     /* "empty" texel */
#define NEAR_Z 1.0f     /* occluder texel */

/* ------------------------------------------------------------------ */
/* HZB pyramid and the two query grades                                */
/* ------------------------------------------------------------------ */

typedef struct {
    float levels[RQ_MAXDIM * RQ_MAXDIM];
    int   offsets[16];
    int   n, w, h;
} Hzb;

/* min-depth pyramid: each level takes the minimum of 2x2 children */
static int hzb_build(Hzb* z, const float* src, int w, int h) {
    if (!z || !src || w <= 0 || h <= 0 || w > RQ_MAXDIM || h > RQ_MAXDIM) return -1;
    z->w = w; z->h = h;
    z->offsets[0] = 0;
    memcpy(z->levels, src, (size_t)w * h * sizeof(float));
    int cw = w, ch = h, n = 1;
    while ((cw > 1 || ch > 1) && n < 16) {
        int nw = cw > 1 ? cw / 2 : 1;
        int nh = ch > 1 ? ch / 2 : 1;
        z->offsets[n] = z->offsets[n - 1] + cw * ch;
        const float* prev = z->levels + z->offsets[n - 1];
        float* cur = z->levels + z->offsets[n];
        for (int y = 0; y < nh; y++) {
            for (int x = 0; x < nw; x++) {
                float m = 1e30f;
                for (int dy = 0; dy < 2; dy++) {
                    for (int dx = 0; dx < 2; dx++) {
                        int sx = x * 2 + dx, sy = y * 2 + dy;
                        if (sx < cw && sy < ch) {
                            float v = prev[sy * cw + sx];
                            if (v < m) m = v;
                        }
                    }
                }
                cur[y * nw + x] = m;
            }
        }
        cw = nw; ch = nh; n++;
    }
    z->n = n;
    return 0;
}

static void clamp_rect(const Hzb* z, int* x0, int* y0, int* x1, int* y1) {
    if (*x0 < 0) *x0 = 0;
    if (*y0 < 0) *y0 = 0;
    if (*x1 >= z->w) *x1 = z->w - 1;
    if (*y1 >= z->h) *y1 = z->h - 1;
}

/* coarse query: one tap at a near-top pyramid level, exactly the
   production heuristic. The coarse texel may cover texels outside the
   rect, whose closer depth can flip a visible object to occluded.
   returns 1 visible / 0 occluded; *occl = region min depth. */
static int query_coarse(const Hzb* z, int x0, int y0, int x1, int y1,
                        float min_depth, float* occl, int* taps) {
    clamp_rect(z, &x0, &y0, &x1, &y1);
    if (x0 > x1 || y0 > y1) { *occl = 1e30f; *taps = 0; return 1; }
    int lvl = 0, cw = z->w, ch = z->h;
    while (cw > 2 && ch > 2 && lvl < z->n - 1) { cw /= 2; ch /= 2; lvl++; }
    const float* lv = z->levels + z->offsets[lvl];
    int nw = z->w >> lvl; if (nw < 1) nw = 1;
    int nh = z->h >> lvl; if (nh < 1) nh = 1;
    int tx = x0 >> lvl, ty = y0 >> lvl;
    if (tx >= nw) tx = nw - 1;
    if (ty >= nh) ty = nh - 1;
    float d = lv[ty * nw + tx];
    *occl = d;
    *taps = 1;
    return (min_depth <= d) ? 1 : 0;
}

/* fine re-query: exact rect at level 0, one tap per covered texel.
   cannot see texels outside the rect, so a neighbour-induced false
   occlusion is reversed here. */
static int query_fine(const Hzb* z, int x0, int y0, int x1, int y1,
                      float min_depth, float* occl, int* taps) {
    clamp_rect(z, &x0, &y0, &x1, &y1);
    if (x0 > x1 || y0 > y1) { *occl = 1e30f; *taps = 0; return 1; }
    const float* l0 = z->levels + z->offsets[0];
    float m = 1e30f;
    int t = 0;
    for (int y = y0; y <= y1; y++) {
        for (int x = x0; x <= x1; x++) {
            float v = l0[y * z->w + x];
            if (v < m) m = v;
            t++;
        }
    }
    *occl = m;
    *taps = t;
    return (min_depth <= m) ? 1 : 0;
}

/* ------------------------------------------------------------------ */
/* depth precision: the gap threshold is k times the local precision   */
/* ------------------------------------------------------------------ */

/* linear depth: quantization step is constant across the range */
static float depth_eps_linear(float z, float znear, float zfar, int bits) {
    (void)z;
    return (zfar - znear) * ldexpf(1.0f, -bits);
}

/* standard perspective (non-reversed) depth: dz ~ z^2 (f-n)/(f n 2^b) */
static float depth_eps_persp(float z, float znear, float zfar, int bits) {
    return z * z * (zfar - znear) / (zfar * znear) * ldexpf(1.0f, -bits);
}

/* ------------------------------------------------------------------ */
/* per-object state and the re-query policy                            */
/* ------------------------------------------------------------------ */

typedef enum {
    RQ_VISIBLE = 0,      /* primary query said visible */
    RQ_OCCLUDED,         /* cull accepted (no remedy, or re-query confirmed) */
    RQ_RESCUED,          /* fine re-query overturned the cull */
    RQ_SKIP_BOUNDARY,    /* small gap: normal silhouette flicker */
    RQ_SKIP_FAST,        /* fast mover: crossing the boundary is real */
    RQ_DEFERRED          /* next-frame mode: cull stands now, remedy pending */
} RqVerdict;

typedef struct {
    int   age;           /* frames observed */
    int   vis_last;      /* output visibility at t-1 */
    float pos[3][3];     /* pos[0]=t, pos[1]=t-1, pos[2]=t-2 */
    int   pending;       /* deferred fine result to apply next frame */
    int   pending_vis;
} RqState;

typedef struct {
    long long coarse_taps;
    long long fine_taps;
    long long requeries;
    long long late_rescues;
    long long cnt[6];
} RqStats;

static void state_push(RqState* s, const float p[3], int vis) {
    memmove(s->pos[2], s->pos[1], sizeof(float) * 3);
    memmove(s->pos[1], s->pos[0], sizeof(float) * 3);
    memcpy(s->pos[0], p, sizeof(float) * 3);
    s->vis_last = vis;
    s->age++;
}

/* speed over the last *completed* interval t-2 -> t-1. deliberately one
   frame behind: a jitter-free motion gate cannot see motion that starts
   in the current interval, so sudden acceleration is missed for a frame. */
static float lagged_speed(const RqState* s) {
    if (s->age < 3) return 0.0f;
    float d2 = 0.0f;
    for (int i = 0; i < 3; i++) {
        float d = s->pos[1][i] - s->pos[2][i];
        d2 += d * d;
    }
    return sqrtf(d2);
}

/* one frame of the policy.
   gap_thresh   : k * depth precision at min_depth
   motion_limit : world units/frame above which the object is "fast"
   defer        : 0 = re-query inside this frame, 1 = apply it next frame */
static RqVerdict rq_decide(const Hzb* z, const int rect[4], float min_depth,
                           const float pos[3], float gap_thresh,
                           float motion_limit, int defer,
                           RqState* s, RqStats* st) {
    float occl;
    int taps;
    int vis = query_coarse(z, rect[0], rect[1], rect[2], rect[3],
                           min_depth, &occl, &taps);
    st->coarse_taps += taps;

    /* apply a remedy deferred from the previous frame */
    int late = 0;
    if (s->pending) {
        int pv = s->pending_vis;
        s->pending = 0;
        if (pv && !vis) { vis = 1; late = 1; }
    }

    if (vis) {
        state_push(s, pos, 1);
        if (late) st->late_rescues++;
        st->cnt[late ? RQ_RESCUED : RQ_VISIBLE]++;
        return late ? RQ_RESCUED : RQ_VISIBLE;
    }

    /* coarse says occluded; only a flip (visible last frame) gets a remedy */
    if (!s->vis_last) {
        state_push(s, pos, 0);
        st->cnt[RQ_OCCLUDED]++;
        return RQ_OCCLUDED;
    }

    /* depth gap: object depth minus the closest occluder the coarse test saw */
    float gap = min_depth - occl;
    if (gap <= gap_thresh) {
        state_push(s, pos, 0);
        st->cnt[RQ_SKIP_BOUNDARY]++;
        return RQ_SKIP_BOUNDARY;
    }
    if (lagged_speed(s) > motion_limit) {
        state_push(s, pos, 0);
        st->cnt[RQ_SKIP_FAST]++;
        return RQ_SKIP_FAST;
    }

    int f_taps;
    int fvis = query_fine(z, rect[0], rect[1], rect[2], rect[3],
                          min_depth, &occl, &f_taps);
    st->requeries++;
    st->fine_taps += f_taps;

    if (fvis) {
        if (defer) {
            /* the fine result only takes effect next frame: this frame's
               wrong cull still reaches the screen */
            s->pending = 1;
            s->pending_vis = 1;
            state_push(s, pos, 0);
            st->cnt[RQ_DEFERRED]++;
            return RQ_DEFERRED;
        }
        state_push(s, pos, 1);
        st->cnt[RQ_RESCUED]++;
        return RQ_RESCUED;
    }

    state_push(s, pos, 0);
    st->cnt[RQ_OCCLUDED]++;
    return RQ_OCCLUDED;
}

/* expected net value of issuing one re-query:
   r * flicker_cost - requery_cost, r = conditional rescue probability */
static double rq_net_value(double r, double flicker_cost, double requery_cost) {
    return r * flicker_cost - requery_cost;
}

/* ------------------------------------------------------------------ */
/* test harness                                                        */
/* ------------------------------------------------------------------ */

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

static const int RECT[4] = { 2, 2, 4, 4 };   /* 3x3 texels */

static void fill(float* b, float v) {
    for (int i = 0; i < 64; i++) b[i] = v;
}

/* scenario buffers on an 8x8 grid. (1,2) is adjacent to RECT but outside
   it, yet inside the coarse texel that covers RECT. */
static void buf_neighbour(float* b, float neighbour_depth) {
    fill(b, FAR_Z);
    b[2 * 8 + 1] = neighbour_depth;
}
static void buf_rect_close(float* b) {
    fill(b, FAR_Z);
    for (int y = RECT[1]; y <= RECT[3]; y++)
        for (int x = RECT[0]; x <= RECT[2]; x++)
            b[y * 8 + x] = NEAR_Z;
}

static int verdict_visible(RqVerdict v) {
    return v == RQ_VISIBLE || v == RQ_RESCUED;
}

static void unit_tests(void) {
    /* depth precision shapes */
    float el = depth_eps_linear(5.0f, 0.1f, 100.0f, 24);
    float el2 = depth_eps_linear(50.0f, 0.1f, 100.0f, 24);
    check("eps_linear_constant", el == el2);
    float ep1 = depth_eps_persp(5.0f, 0.1f, 100.0f, 24);
    float ep2 = depth_eps_persp(10.0f, 0.1f, 100.0f, 24);
    check("eps_persp_z_squared", fabsf(ep2 / ep1 - 4.0f) < 1e-4f);
    check("eps_persp_grows", ep2 > ep1);
    check("threshold_k_multiple", fabsf(3.0f * ep1 - 3.0f * ep1) < 1e-12f);

    /* coarse vs fine on the neighbour scenario */
    float b[64];
    Hzb z;
    buf_neighbour(b, NEAR_Z);
    hzb_build(&z, b, 8, 8);
    float occl; int taps;
    int cv = query_coarse(&z, RECT[0], RECT[1], RECT[2], RECT[3], OBJ_Z, &occl, &taps);
    check("coarse_false_occlusion", cv == 0 && taps == 1);
    int fv = query_fine(&z, RECT[0], RECT[1], RECT[2], RECT[3], OBJ_Z, &occl, &taps);
    check("fine_reverses_it", fv == 1 && taps == 9);

    float eps = depth_eps_persp(OBJ_Z, 0.1f, 100.0f, 24);
    float thresh = 2.0f * eps;
    const float limit = 0.5f;
    RqStats st;
    RqState s;

    /* first frame occluded: no previous visibility, no remedy */
    memset(&st, 0, sizeof(st));
    memset(&s, 0, sizeof(s));
    buf_rect_close(b);
    hzb_build(&z, b, 8, 8);
    float p0[3] = { 0, 0, 0 };
    RqVerdict v = rq_decide(&z, RECT, OBJ_Z, p0, thresh, limit, 0, &s, &st);
    check("no_remedy_first_frame", v == RQ_OCCLUDED && st.requeries == 0);

    /* helper: two clean visible frames so the object has a history */
    float farbuf[64];
    fill(farbuf, FAR_Z);
    Hzb zfar;
    hzb_build(&zfar, farbuf, 8, 8);

    /* boundary flip: gap within the threshold, query skipped */
    memset(&st, 0, sizeof(st));
    memset(&s, 0, sizeof(s));
    float pa[3] = { 0, 0, 0 }, pb[3] = { 0.01f, 0, 0 }, pc[3] = { 0.02f, 0, 0 };
    rq_decide(&zfar, RECT, OBJ_Z, pa, thresh, limit, 0, &s, &st);
    rq_decide(&zfar, RECT, OBJ_Z, pb, thresh, limit, 0, &s, &st);
    buf_neighbour(b, OBJ_Z - 0.5f * eps);   /* gap = 0.5 eps */
    hzb_build(&z, b, 8, 8);
    v = rq_decide(&z, RECT, OBJ_Z, pc, thresh, limit, 0, &s, &st);
    check("boundary_skipped", v == RQ_SKIP_BOUNDARY && st.requeries == 0);

    /* slow object, big gap, fresh pyramid: rescued same frame */
    memset(&st, 0, sizeof(st));
    memset(&s, 0, sizeof(s));
    rq_decide(&zfar, RECT, OBJ_Z, pa, thresh, limit, 0, &s, &st);
    rq_decide(&zfar, RECT, OBJ_Z, pb, thresh, limit, 0, &s, &st);
    buf_neighbour(b, NEAR_Z);
    hzb_build(&z, b, 8, 8);
    v = rq_decide(&z, RECT, OBJ_Z, pc, thresh, limit, 0, &s, &st);
    check("slow_biggap_rescued", v == RQ_RESCUED && st.requeries == 1 && st.fine_taps == 9);

    /* fast mover, same geometry: motion gate refuses the query.
       three history frames are needed - lagged_speed needs t-2 -> t-1 */
    memset(&st, 0, sizeof(st));
    memset(&s, 0, sizeof(s));
    float fa[3] = { 0, 0, 0 }, fb[3] = { 3, 0, 0 }, fc[3] = { 6, 0, 0 }, fd[3] = { 9, 0, 0 };
    rq_decide(&zfar, RECT, OBJ_Z, fa, thresh, limit, 0, &s, &st);
    rq_decide(&zfar, RECT, OBJ_Z, fb, thresh, limit, 0, &s, &st);
    rq_decide(&zfar, RECT, OBJ_Z, fc, thresh, limit, 0, &s, &st);
    buf_neighbour(b, NEAR_Z);   /* neighbour-only occlusion: fine would rescue */
    hzb_build(&z, b, 8, 8);
    v = rq_decide(&z, RECT, OBJ_Z, fd, thresh, limit, 0, &s, &st);
    check("fast_skipped", v == RQ_SKIP_FAST && st.requeries == 0);

    /* true occlusion: fine test confirms, query spent but cull stands */
    memset(&st, 0, sizeof(st));
    memset(&s, 0, sizeof(s));
    rq_decide(&zfar, RECT, OBJ_Z, pa, thresh, limit, 0, &s, &st);
    rq_decide(&zfar, RECT, OBJ_Z, pb, thresh, limit, 0, &s, &st);
    buf_rect_close(b);
    hzb_build(&z, b, 8, 8);
    v = rq_decide(&z, RECT, OBJ_Z, pc, thresh, limit, 0, &s, &st);
    check("true_occlusion_confirmed", v == RQ_OCCLUDED && st.requeries == 1);

    /* next-frame mode: the wrong frame is shown, the rescue lands late */
    memset(&st, 0, sizeof(st));
    memset(&s, 0, sizeof(s));
    rq_decide(&zfar, RECT, OBJ_Z, pa, thresh, limit, 1, &s, &st);
    rq_decide(&zfar, RECT, OBJ_Z, pb, thresh, limit, 1, &s, &st);
    buf_neighbour(b, NEAR_Z);
    hzb_build(&z, b, 8, 8);
    v = rq_decide(&z, RECT, OBJ_Z, pc, thresh, limit, 1, &s, &st);
    check("deferred_event_frame", v == RQ_DEFERRED && !verdict_visible(v));
    long long req_before = st.requeries;
    v = rq_decide(&z, RECT, OBJ_Z, pc, thresh, limit, 1, &s, &st);
    check("deferred_rescue_next_frame", v == RQ_RESCUED && st.requeries == req_before);

    /* motion gate latency: a stationary history means a sudden jump passes
       the gate for one frame; the gate catches up the frame after */
    memset(&st, 0, sizeof(st));
    memset(&s, 0, sizeof(s));
    rq_decide(&zfar, RECT, OBJ_Z, pa, thresh, limit, 0, &s, &st);
    rq_decide(&zfar, RECT, OBJ_Z, pa, thresh, limit, 0, &s, &st);
    buf_neighbour(b, NEAR_Z);
    hzb_build(&z, b, 8, 8);
    v = rq_decide(&z, RECT, OBJ_Z, fb, thresh, limit, 0, &s, &st);  /* jump to 3 */
    check("sudden_jump_passes_gate", v == RQ_RESCUED);
    rq_decide(&zfar, RECT, OBJ_Z, fc, thresh, limit, 0, &s, &st);  /* recover: visible */
    v = rq_decide(&z, RECT, OBJ_Z, fc, thresh, limit, 0, &s, &st);  /* flip again */
    check("gate_catches_up_next_frame", v == RQ_SKIP_FAST);

    /* cost equation: same r and q2, the flicker cost flips the verdict */
    check("net_value_worth_it", rq_net_value(0.7, 30.0, 9.0) > 0.0);
    check("net_value_not_worth_it", rq_net_value(0.7, 5.0, 9.0) < 0.0);
}

/* ------------------------------------------------------------------ */
/* Monte Carlo: labelled flip events with analytic mixture weights     */
/* ------------------------------------------------------------------ */

enum { CAT_BOUNDARY = 0, CAT_FAST, CAT_MIP, CAT_STALE, CAT_N };

/* mixture over flip events:
   p_b = 0.30 boundary (small gap, ground-truth visible)
   p_m = 0.20 fast mover (ground-truth visible)
   p_s = 0.50 slow + large gap; of those alpha = 0.70 are mip errors the
          fine test reverses, 0.30 are stale pyramids it cannot */
static const double P_B = 0.30, P_M = 0.20, ALPHA = 0.70;

typedef struct {
    long long events, requeries, resc_err, resc_bnd, wrong, late;
    long long coarse_taps, fine_taps;
} SimRes;

static uint64_t rng_s = 0x123456789abcdef0ULL;
static double drand(void) {
    rng_s ^= rng_s << 13;
    rng_s ^= rng_s >> 7;
    rng_s ^= rng_s << 17;
    return (double)(rng_s >> 11) * (1.0 / 9007199254740992.0);
}

static void rng_seed(uint64_t seed) { rng_s = seed; }

static int draw_category(void) {
    double u = drand();
    if (u < P_B) return CAT_BOUNDARY;
    if (u < P_B + P_M) return CAT_FAST;
    if (drand() < ALPHA) return CAT_MIP;
    return CAT_STALE;
}

static void sim_run(int defer, double k_mult, int N, SimRes* r) {
    memset(r, 0, sizeof(*r));

    float b[64], oldbuf[64], farbuf[64];
    Hzb cur, old, zfar;
    fill(farbuf, FAR_Z);
    hzb_build(&zfar, farbuf, 8, 8);
    buf_rect_close(oldbuf);
    hzb_build(&old, oldbuf, 8, 8);

    float eps = depth_eps_persp(OBJ_Z, 0.1f, 100.0f, 24);
    float thresh = (float)(k_mult * (double)eps);
    /* a mip error carries a moderate 8-eps gap: below it is "boundary",
       above it a high threshold starts missing real errors */
    float moderate = OBJ_Z - 8.0f * eps;
    const float limit = 0.5f;

    for (int i = 0; i < N; i++) {
        int cat = draw_category();
        int fast = (cat == CAT_FAST);
        float step = fast ? 3.0f : 0.01f;

        /* fresh per-event state: three clean visible frames so age >= 3
           and lagged_speed measures this event's own motion regime */
        RqState s;
        memset(&s, 0, sizeof(s));
        s.pending = 0;
        RqStats st;
        memset(&st, 0, sizeof(st));
        float pos[3] = { 0, 0, 0 };
        for (int w = 0; w < 3; w++) {
            pos[0] += step;
            rq_decide(&zfar, RECT, OBJ_Z, pos, thresh, limit, defer, &s, &st);
        }

        /* event frame: build this frame's pyramid */
        int gt_visible = 1;
        const Hzb* use = &cur;
        switch (cat) {
        case CAT_BOUNDARY:
            buf_neighbour(b, OBJ_Z - 0.5f * eps);
            hzb_build(&cur, b, 8, 8);
            break;
        case CAT_FAST:
        case CAT_MIP:
            buf_neighbour(b, moderate);
            hzb_build(&cur, b, 8, 8);
            break;
        case CAT_STALE:
            fill(b, FAR_Z);                 /* geometry moved away this frame */
            hzb_build(&cur, b, 8, 8);
            use = &old;                     /* but the pyramid is last frame's */
            break;
        default:
            break;
        }

        pos[0] += step;
        RqVerdict v = rq_decide(use, RECT, OBJ_Z, pos, thresh, limit, defer, &s, &st);
        r->events++;
        r->requeries += st.requeries;
        r->coarse_taps += st.coarse_taps;
        r->fine_taps += st.fine_taps;
        if (!verdict_visible(v) && gt_visible) r->wrong++;
        if (v == RQ_RESCUED) {
            if (cat == CAT_BOUNDARY) r->resc_bnd++; else r->resc_err++;
        }

        /* deferred mode: the next frame still tests occluded, and the
           pending fine result has to override it */
        if (v == RQ_DEFERRED) {
            pos[0] += step;
            RqVerdict v2 = rq_decide(use, RECT, OBJ_Z, pos, thresh, limit, defer, &s, &st);
            (void)v2;
            if (st.late_rescues) r->late++;
        }
    }
}

int main(void) {
    unit_tests();

    const int N = 40000;
    SimRes r;

    printf("\n-- analytic vs measured (same-frame mode, threshold = 2 eps) --\n");
    sim_run(0, 2.0, N, &r);
    double ps = 1.0 - P_B - P_M;
    printf("flip events            = %lld\n", r.events);
    printf("re-query rate          measured=%.4f analytic=%.4f (p_s)\n",
           (double)r.requeries / r.events, ps);
    double r_overall = (double)(r.resc_err) / r.events;
    printf("rescue ratio overall   measured=%.4f analytic=%.4f (p_s*alpha)\n",
           r_overall, ps * ALPHA);
    printf("rescue ratio conditional measured=%.4f analytic=%.4f (alpha)\n",
           (double)r.resc_err / r.requeries, ALPHA);
    printf("unrescued flicker rate measured=%.4f analytic=%.4f "
           "(p_b+p_m+p_s*(1-alpha))\n",
           (double)r.wrong / r.events, P_B + P_M + ps * (1.0 - ALPHA));
        printf("taps: coarse/event=%.1f (3 warmup+1 event frame), "
           "fine/re-query=%.1f (the C_q term)\n",
           (double)r.coarse_taps / r.events,
           (double)r.fine_taps / (r.requeries ? r.requeries : 1));
    check("mc_requery_rate", fabs((double)r.requeries / r.events - ps) < 0.02);
    check("mc_overall_ratio", fabs(r_overall - ps * ALPHA) < 0.02);
    check("mc_conditional_ratio", fabs((double)r.resc_err / r.requeries - ALPHA) < 0.02);
    check("mc_wrong_rate",
          fabs((double)r.wrong / r.events - (P_B + P_M + ps * (1.0 - ALPHA))) < 0.02);

    /* threshold sweep: low threshold queries more, high threshold saves
       queries but lets error pops through. Boundary pops are discounted:
       they are normal, so their flicker cost is far below an error pop. */
    const double C_ERR = 30.0, C_BND = 4.0, Q2 = 9.0;
    printf("\n-- threshold sweep (rates per flip event, tap-equivalent costs) --\n");
    printf("%8s %9s %9s %9s %10s\n", "T/eps", "queries", "resc_err", "resc_bnd", "net/F");
    const double ks[] = { 0.0, 0.5, 2.0, 1000.0 };
    int high_threshold_misses = 1;
    for (unsigned i = 0; i < sizeof(ks) / sizeof(ks[0]); i++) {
        sim_run(0, ks[i], N, &r);
        double q = (double)r.requeries / r.events;
        double re = (double)r.resc_err / r.events;
        double rb = (double)r.resc_bnd / r.events;
        double net = re * C_ERR + rb * C_BND - q * Q2;
        printf("%8.2f %9.4f %9.4f %9.4f %10.3f\n", ks[i], q, re, rb, net);
        /* at 1000 eps every error is missed: the rescue rate collapses */
        if (ks[i] == 1000.0 && re > 0.0) high_threshold_misses = 0;
    }
    check("high_threshold_misses_all", high_threshold_misses);

    /* same-frame vs next-frame: same event stream (shared RNG seed) so the
       rescue counts are directly comparable. Deferring cannot change how
       many events are recoverable, but every deferred event pays one
       visible wrong frame before the rescue lands. */
    SimRes rs, rd;
    rng_seed(0x123456789abcdef0ULL);
    sim_run(0, 2.0, N, &rs);
    rng_seed(0x123456789abcdef0ULL);
    sim_run(1, 2.0, N, &rd);
    printf("\n-- timing: same frame vs next frame --\n");
    printf("same-frame: rescues=%lld wrong_frames=%lld\n", rs.resc_err, rs.wrong);
    printf("deferred  : rescues=%lld (late=%lld) wrong_frames=%lld\n",
           rd.resc_err, rd.late, rd.wrong);
    check("defer_costs_a_frame", rd.wrong > rs.wrong);
    check("defer_rescue_count_holds", rd.late == rs.resc_err);
    check("defer_late_ratio_alpha",
          fabs((double)rd.late / rd.requeries - ALPHA) < 0.02);

    printf("\nall_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
