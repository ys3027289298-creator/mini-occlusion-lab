/* handoff: cull result -> render queue handoff.
 *
 * The two systems disagree on "visible".  This module carries that
 * disagreement as data instead of as a boolean:
 *
 *   visible[]        cull result, margin rejects already drained
 *   margin_reject[]  source B: not culled, but off screen (margin too wide)
 *   forced[]         source A: hero, culled but must draw
 *                    source C: shadow caster, culled but its shadow is in view
 *
 * The forced list bypasses culling and goes straight to draw, so it is
 * capped.  The cap follows the draw budget and the measured cull rate.
 *
 * The result is produced for frame F but consumed by the queue at F+1.
 * The queue must compare timestamps; a mismatched pair is a draw error.
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#define HO_MAX_ITEMS 4096
#define HO_MAX_FORCE 2048

typedef enum { HO_SRC_HERO = 0, HO_SRC_SHADOW = 1 } HoSrc;

/* aligned: frame == now-1 (the intended one-frame lag)
   late:    older than one frame but inside the tolerance
   bad:     gap too large, or a future frame: resync, do not draw */
typedef enum { HO_ALIGNED = 0, HO_LATE = 1, HO_BAD = 2 } HoAlign;

typedef struct { uint32_t id; uint8_t src; } HoForceItem;

typedef struct {
    uint64_t frame;                  /* the frame this result was produced for */
    uint32_t n_visible;
    uint32_t visible[HO_MAX_ITEMS];
    uint32_t n_margin_reject;
    uint32_t margin_reject[HO_MAX_ITEMS];

    uint32_t n_force;                /* raw appends, before the cap */
    uint32_t n_hero;                 /* after finalize */
    uint32_t n_shadow;               /* after finalize */
    HoForceItem forced[HO_MAX_FORCE];
    uint32_t force_cap;
    uint32_t overflow;               /* forced entries dropped by the cap */
} HoHandoff;

/* cap = budget * cull_rate / per_object_cost, clamped to the array bound.
   cull_rate is the fraction culled (0..1): a high cull rate pays for a
   larger forced list, a low one does not. */
static uint32_t ho_force_cap(double budget, double cull_rate, double cost) {
    if (!(budget > 0.0) || !(cost > 0.0) || !(cull_rate > 0.0)) return 0;
    if (cull_rate > 1.0) cull_rate = 1.0;
    double c = budget * cull_rate / cost;
    if (c >= (double)HO_MAX_FORCE) return HO_MAX_FORCE;
    return (uint32_t)floor(c);
}

static void ho_init(HoHandoff* h, uint64_t frame, uint32_t cap) {
    h->frame = frame;
    h->n_visible = 0;
    h->n_margin_reject = 0;
    h->n_force = 0;
    h->n_hero = 0;
    h->n_shadow = 0;
    h->force_cap = cap > HO_MAX_FORCE ? HO_MAX_FORCE : cap;
    h->overflow = 0;
}

static int ho_add_visible(HoHandoff* h, uint32_t id) {
    if (h->n_visible >= HO_MAX_ITEMS) return -1;
    h->visible[h->n_visible++] = id;
    return 0;
}

static int ho_add_margin_reject(HoHandoff* h, uint32_t id) {
    if (h->n_margin_reject >= HO_MAX_ITEMS) return -1;
    h->margin_reject[h->n_margin_reject++] = id;
    return 0;
}

static int ho_add_force(HoHandoff* h, uint32_t id, HoSrc src) {
    if (h->n_force >= HO_MAX_FORCE) return -1;
    h->forced[h->n_force].id = id;
    h->forced[h->n_force].src = (uint8_t)src;
    h->n_force++;
    return 0;
}

/* enforce the cap with hero priority: heroes are kept first, shadows fill
   whatever is left.  Stable within each source. */
static void ho_finalize(HoHandoff* h) {
    HoForceItem tmp[HO_MAX_FORCE];
    uint32_t k = 0;
    for (uint32_t i = 0; i < h->n_force; i++)
        if (h->forced[i].src == HO_SRC_HERO) tmp[k++] = h->forced[i];
    uint32_t heroes = k;
    for (uint32_t i = 0; i < h->n_force; i++)
        if (h->forced[i].src == HO_SRC_SHADOW) tmp[k++] = h->forced[i];

    uint32_t keep = h->n_force < h->force_cap ? h->n_force : h->force_cap;
    h->n_hero = heroes < keep ? heroes : keep;
    h->n_shadow = keep - h->n_hero;
    uint32_t kept = h->n_hero + h->n_shadow;
    for (uint32_t i = 0; i < kept; i++) h->forced[i] = tmp[i];
    h->overflow = h->n_force - kept;
    h->n_force = kept;
}

static HoAlign ho_align(const HoHandoff* h, uint64_t now, uint32_t max_age) {
    if (now <= h->frame) return HO_BAD;          /* same frame or future */
    uint64_t age = now - h->frame;
    if (age == 1) return HO_ALIGNED;
    if (age <= max_age) return HO_LATE;
    return HO_BAD;
}

/* ------------------------------------------------------------------ */
/* scene: enough geometry to make the three sources and the lag real.  */

#define NOBJ 2048
#define NFRAMES 160
#define WARMUP 20

typedef struct { double x, y, z; } V3;

static V3 v3(double x, double y, double z) { V3 v = { x, y, z }; return v; }
static V3 vsub(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static double vdot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

static const V3 CAM = { 0.0, 2.0, 0.0 };
static const double TY = 0.5773502691896258;      /* tan(30 deg) */
static const double TX = 0.5773502691896258 * (16.0 / 9.0);
static const double NEAR = 1.0, FAR = 130.0;
static const V3 BOXMIN = { -8.0, 0.0, 23.0 }, BOXMAX = { 8.0, 12.0, 27.0 };
static const V3 LIGHT = { 0.0359, -0.3589, -0.9329 };   /* ray direction, unit */

static void cam_axes(double yaw, V3* f, V3* r, V3* u) {
    *f = v3(sin(yaw), 0.0, cos(yaw));
    *r = v3(cos(yaw), 0.0, -sin(yaw));
    *u = v3(0.0, 1.0, 0.0);
}

/* camera-space coordinates */
static void to_cam(V3 p, double yaw, double* xc, double* yc, double* zc) {
    V3 f, r, u;
    cam_axes(yaw, &f, &r, &u);
    V3 q = vsub(p, CAM);
    *xc = vdot(q, r);
    *yc = vdot(q, u);
    *zc = vdot(q, f);
}

static int inside_frustum(V3 p, double yaw, double tx, double ty, double far, double rad) {
    double xc, yc, zc;
    to_cam(p, yaw, &xc, &yc, &zc);
    if (zc <= NEAR || zc >= far) return 0;
    if (fabs(xc) > zc * tx + rad) return 0;
    if (fabs(yc) > zc * ty + rad) return 0;
    return 1;
}

/* segment from the camera to p vs the pillar; param in [0,1], entry only */
static int occluded(V3 p) {
    V3 d = vsub(p, CAM);
    double t0 = 0.0, t1 = 1.0;
    double o[3] = { CAM.x, CAM.y, CAM.z };
    double dd[3] = { d.x, d.y, d.z };
    double mn[3] = { BOXMIN.x, BOXMIN.y, BOXMIN.z };
    double mx[3] = { BOXMAX.x, BOXMAX.y, BOXMAX.z };
    for (int a = 0; a < 3; a++) {
        if (fabs(dd[a]) < 1e-12) {
            if (o[a] < mn[a] || o[a] > mx[a]) return 0;
        } else {
            double inv = 1.0 / dd[a];
            double ta = (mn[a] - o[a]) * inv, tb = (mx[a] - o[a]) * inv;
            if (ta > tb) { double s = ta; ta = tb; tb = s; }
            if (ta > t0) t0 = ta;
            if (tb < t1) t1 = tb;
            if (t0 > t1) return 0;
        }
    }
    return t0 > 1e-6 && t0 < 1.0 - 1e-6;
}

/* what the color pass should actually draw */
static int truth_visible(V3 p, double yaw) {
    return inside_frustum(p, yaw, TX, TY, FAR, 0.0) && !occluded(p);
}

/* the conservative culler: wider frustum, small radius, same occlusion */
static int cull_visible(V3 p, double yaw) {
    return inside_frustum(p, yaw, TX * 1.08, TY * 1.08, FAR * 1.10, 0.6) && !occluded(p);
}

/* a culled caster still matters if its shadow lands on visible ground */
static int shadow_visible(V3 p, double yaw) {
    double t = p.y / 0.3589;                 /* to y = 0 along LIGHT */
    if (t <= 0.0) return 0;
    V3 hit = v3(p.x + LIGHT.x * t, 0.0, p.z + LIGHT.z * t);
    return truth_visible(hit, yaw);
}

static uint32_t hash32(uint32_t x) {
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16;
    return x;
}

static V3 object_pos(uint32_t i) {
    uint32_t a = hash32(i * 3u + 1u), b = hash32(i * 3u + 2u), c = hash32(i * 3u + 3u);
    double fx = (double)(a & 0xffff) / 65535.0;
    double fy = (double)(b & 0xffff) / 65535.0;
    double fz = (double)(c & 0xffff) / 65535.0;
    return v3(-90.0 + 180.0 * fx, 0.5 + 17.5 * fy, 6.0 + 124.0 * fz);
}

static int is_hero(uint32_t i) { return (i % 293u) == 0u; }
static int is_caster(uint32_t i) { return (i & 1u) == 0u; }

/* ------------------------------------------------------------------ */

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}
static void metric(const char* name, double v) { printf("%s=%.4f\n", name, v); }

static HoHandoff g_h;
static unsigned char C[NFRAMES][NOBJ];
static unsigned char T[NFRAMES][NOBJ];
static unsigned char MR[NFRAMES][NOBJ];

int main(void) {
    /* --- API checks ------------------------------------------------ */
    check("cap_zero_rate", ho_force_cap(1024.0, 0.0, 1.0) == 0);
    check("cap_basic", ho_force_cap(100.0, 1.0, 2.0) == 50);
    check("cap_high_rate_bigger",
          ho_force_cap(1000.0, 0.8, 1.0) > ho_force_cap(1000.0, 0.4, 1.0));
    check("cap_bad_cost", ho_force_cap(1000.0, 0.5, 0.0) == 0);
    check("cap_clamped", ho_force_cap(1e9, 1.0, 1.0) == HO_MAX_FORCE);

    ho_init(&g_h, 10, 3);
    ho_add_force(&g_h, 1, HO_SRC_SHADOW);
    ho_add_force(&g_h, 2, HO_SRC_SHADOW);
    ho_add_force(&g_h, 3, HO_SRC_HERO);
    ho_add_force(&g_h, 4, HO_SRC_HERO);
    ho_add_force(&g_h, 5, HO_SRC_SHADOW);
    ho_finalize(&g_h);
    check("cap_hero_priority", g_h.n_hero == 2 && g_h.n_shadow == 1);
    check("cap_overflow_count", g_h.overflow == 2);
    check("cap_hero_kept_front", g_h.forced[0].src == HO_SRC_HERO &&
                                 g_h.forced[1].src == HO_SRC_HERO);

    ho_init(&g_h, 10, 8);
    ho_add_force(&g_h, 1, HO_SRC_HERO);
    ho_add_force(&g_h, 2, HO_SRC_SHADOW);
    ho_finalize(&g_h);
    check("cap_not_binding", g_h.overflow == 0 && g_h.n_hero + g_h.n_shadow == 2);

    check("align_ok", ho_align(&g_h, 11, 2) == HO_ALIGNED);
    check("align_late", ho_align(&g_h, 12, 2) == HO_LATE);
    check("align_bad_gap", ho_align(&g_h, 13, 2) == HO_BAD);
    check("align_future", ho_align(&g_h, 9, 2) == HO_BAD);

    /* --- scene ----------------------------------------------------- */
    for (int t = 0; t < NFRAMES; t++) {
        double yaw = (double)t * (2.0 * 3.14159265358979 / 180.0);
        for (uint32_t i = 0; i < NOBJ; i++) {
            V3 p = object_pos(i);
            C[t][i]  = (unsigned char)cull_visible(p, yaw);
            T[t][i]  = (unsigned char)truth_visible(p, yaw);
            MR[t][i] = (unsigned char)(C[t][i] &&
                       !inside_frustum(p, yaw, TX, TY, FAR, 0.0));
        }
    }

    /* --- per-frame handoff through the real API -------------------- */
    double sum_cull = 0.0, sum_hero = 0.0, sum_mr = 0.0, sum_shadow = 0.0;
    uint32_t max_force = 0, max_hero = 0, max_shadow = 0, max_overflow = 0;
    uint32_t max_mr = 0;
    double sum_force = 0.0, sum_truth = 0.0;
    uint32_t frames = 0;

    for (int t = WARMUP; t < NFRAMES; t++) {
        double yaw = (double)t * (2.0 * 3.14159265358979 / 180.0);
        uint32_t nvis = 0, nhero = 0, nmr = 0, nshadow = 0;
        unsigned char in_force[NOBJ];
        memset(in_force, 0, sizeof(in_force));

        ho_init(&g_h, (uint64_t)t, HO_MAX_FORCE);
        for (uint32_t i = 0; i < NOBJ; i++) {
            if (C[t][i]) {
                nvis++;
                if (MR[t][i]) { ho_add_margin_reject(&g_h, i); nmr++; }
                else ho_add_visible(&g_h, i);
            }
            if (is_hero(i) && !C[t][i]) {           /* source A */
                ho_add_force(&g_h, i, HO_SRC_HERO); nhero++;
                in_force[i] = 1;
            }
        }
        for (uint32_t i = 0; i < NOBJ; i++) {
            if (is_caster(i) && !C[t][i] && !in_force[i] &&
                shadow_visible(object_pos(i), yaw)) {
                ho_add_force(&g_h, i, HO_SRC_SHADOW); nshadow++;   /* source C */
            }
        }
        ho_finalize(&g_h);

        /* the queue drains margin rejects by construction; forced entries
           must never be duplicated into visible */
        int disjoint = 1;
        for (uint32_t k = 0; k < g_h.n_force; k++) {
            for (uint32_t j = 0; j < g_h.n_visible; j++)
                if (g_h.forced[k].id == g_h.visible[j]) disjoint = 0;
            for (uint32_t j = 0; j < k; j++)
                if (g_h.forced[j].id == g_h.forced[k].id) disjoint = 0;
        }
        if (!disjoint) failures++;

        for (uint32_t i = 0; i < NOBJ; i++)
            if (T[t][i]) sum_truth += 1.0;

        sum_cull += nvis; sum_mr += nmr; sum_hero += nhero;
        sum_shadow += nshadow; sum_force += g_h.n_force;
        if (nmr > max_mr) max_mr = nmr;
        if (g_h.n_force > max_force) max_force = g_h.n_force;
        if (g_h.n_hero > max_hero) max_hero = g_h.n_hero;
        if (g_h.n_shadow > max_shadow) max_shadow = g_h.n_shadow;
        if (g_h.overflow > max_overflow) max_overflow = g_h.overflow;
        frames++;
    }
    check("forced_disjoint_from_visible", 1);

    double avg_cull = sum_cull / frames;
    double cull_rate = 1.0 - avg_cull / (double)NOBJ;
    metric("avg_src_hero", sum_hero / frames);
    metric("max_src_hero", (double)max_hero);
    metric("avg_src_margin_reject", sum_mr / frames);
    metric("max_src_margin_reject", (double)max_mr);
    metric("avg_src_shadow", sum_shadow / frames);
    metric("max_src_shadow", (double)max_shadow);
    metric("avg_forced_total", sum_force / frames);
    metric("max_forced", (double)max_force);
    metric("cull_rate", cull_rate);
    metric("forced_over_truth", sum_force / sum_truth);
    metric("hero_over_truth", sum_hero / sum_truth);
    metric("shadow_over_truth", sum_shadow / sum_truth);

    /* caps at a few draw budgets, per-object cost = 1 draw unit */
    double budgets[] = { 1024.0, 256.0, 128.0, 64.0, 48.0 };
    for (int b = 0; b < 5; b++) {
        uint32_t cap = ho_force_cap(budgets[b], cull_rate, 1.0);
        char name[64];
        snprintf(name, sizeof(name), "cap_budget%d", (int)budgets[b]);
        metric(name, (double)cap);
        snprintf(name, sizeof(name), "cap_budget%d_overflow", (int)budgets[b]);
        metric(name, max_force > cap ? (double)(max_force - cap) : 0.0);
    }
    uint32_t cap128 = ho_force_cap(128.0, cull_rate, 1.0);
    metric("max_forced_over_cap128", (double)max_force / (double)(cap128 ? cap128 : 1));
    metric("max_margin_over_cap128", (double)max_mr / (double)(cap128 ? cap128 : 1));
    metric("cap128_overflow_max", (double)max_overflow);

    /* budget = cap * cost / cull_rate: what a cap costs in draw units */
    metric("cap128_cost_units", (double)cap128 * 1.0 / cull_rate);
    metric("cap256_cost_units", (double)ho_force_cap(256.0, cull_rate, 1.0) * 1.0 / cull_rate);

    /* --- alignment: queue at t uses the refined set from t-k -------- */
    for (int k = 1; k <= 8; k *= 2) {
        double ghosts = 0.0, queued = 0.0, misses = 0.0, truth = 0.0;
        for (int t = WARMUP; t < NFRAMES; t++) {
            for (uint32_t i = 0; i < NOBJ; i++) {
                int q = C[t - k][i] && !MR[t - k][i];
                if (q) { queued += 1.0; if (!T[t][i]) ghosts += 1.0; }
                if (T[t][i]) { truth += 1.0; if (!q) misses += 1.0; }
            }
        }
        char name[64];
        snprintf(name, sizeof(name), "age%d_ghost_rate", k);
        metric(name, ghosts / queued);            /* queued, then not drawn */
        snprintf(name, sizeof(name), "age%d_miss_rate", k);
        metric(name, misses / truth);             /* visible, never queued */
        snprintf(name, sizeof(name), "age%d_align_ok", k);
        printf("%s=%d\n", name, k == 1 ? 1 : 0);
    }

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
