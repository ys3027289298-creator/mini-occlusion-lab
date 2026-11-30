
/* stale: every-other-frame depth rebuild.
 *
 * Questions answered here, all measured on a deterministic synthetic scene:
 *   1. per-object texel threshold: world one-frame displacement whose screen
 *      projection is one depth-map texel, and the fraction of objects over it;
 *   2. fresh-vs-stale oracle: rasterize frame t (stale) and t+1 (fresh), run
 *      the same HZB-style box test against both, count decision disagreements;
 *   3. cross-object contamination: texels whose owning object changed, the
 *      swept-rect estimator built from all movers, and blame for every flip.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define W 160
#define H 120
#define MAXN 140
#define INF 1e30f

/* camera: pinhole at origin looking down -Z, depth stored as positive z */
#define FOV_Y 1.04719755f          /* 60 degrees */
#define FOCAL ((H) / (2.0f * tanf(FOV_Y * 0.5f)))

/* HZB queries sample coarse levels; dilate swept regions by the typical
   query footprint (2^level texels) so the estimator stays conservative */
#define QUERY_DILATION 2

typedef struct {
    float cx, cy, cz;             /* center, cz = view-space depth */
    float hx, hy, hz;             /* half extents */
    float vx, vy, vz;             /* per-frame world velocity */
} Obj;

typedef struct { int x0, y0, x1, y1; float near_z; } Rect;

static unsigned rng_state = 0x12345678u;
static float rnd(void) {
    rng_state = rng_state * 1664525u + 1013904223u;
    return (rng_state >> 8) * (1.0f / 16777216.0f);
}

static void project(float x, float z, float y, float* px, float* py) {
    *px = FOCAL * x / z + W * 0.5f;
    *py = -FOCAL * y / z + H * 0.5f;
}

/* screen rect and nearest depth of a box; conservative 2D fill */
static Rect box_rect(const Obj* o, float cx, float cy, float cz) {
    Rect r = { W, H, -1, -1, cz - o->hz };
    for (int k = 0; k < 8; k++) {
        float x = cx + ((k & 1) ? o->hx : -o->hx);
        float y = cy + ((k & 2) ? o->hy : -o->hy);
        float z = cz + ((k & 4) ? o->hz : -o->hz);
        float px, py;
        project(x, z, y, &px, &py);
        int ix = (int)floorf(px), iy = (int)floorf(py);
        if (ix < r.x0) r.x0 = ix;
        if (iy < r.y0) r.y0 = iy;
        if (ix > r.x1) r.x1 = ix;
        if (iy > r.y1) r.y1 = iy;
    }
    if (r.x0 < 0) r.x0 = 0;
    if (r.y0 < 0) r.y0 = 0;
    if (r.x1 >= W) r.x1 = W - 1;
    if (r.y1 >= H) r.y1 = H - 1;
    return r;
}

static void rasterize(const Obj* objs, const float* pos, int n,
                      float* depth, int* owner) {
    for (int i = 0; i < W * H; i++) { depth[i] = INF; owner[i] = -1; }
    for (int i = 0; i < n; i++) {
        Rect r = box_rect(&objs[i], pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]);
        if (r.x0 > r.x1) continue;
        for (int y = r.y0; y <= r.y1; y++) {
            for (int x = r.x0; x <= r.x1; x++) {
                int idx = y * W + x;
                if (r.near_z < depth[idx]) {
                    depth[idx] = r.near_z;
                    owner[idx] = i;
                }
            }
        }
    }
}

/* HZB-style test at level 0 with self-owned texels masked out: isolates the
   effect of *other* objects' stale depth on this query */
static int query_visible(const Obj* o, int self, const float* pos,
                         const float* depth, const int* owner) {
    Rect r = box_rect(o, pos[self * 3], pos[self * 3 + 1], pos[self * 3 + 2]);
    if (r.x0 > r.x1) return 1;                  /* offscreen: frustum stage's job */
    float d = INF;
    for (int y = r.y0; y <= r.y1; y++) {
        for (int x = r.x0; x <= r.x1; x++) {
            int idx = y * W + x;
            if (owner[idx] == self) continue;  /* mask own stale/new pixels */
            if (depth[idx] < d) d = depth[idx];
        }
    }
    return r.near_z <= d ? 1 : 0;
}

static void fill_rect(unsigned char* m, int x0, int y0, int x1, int y1) {
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 >= W) x1 = W - 1;
    if (y1 >= H) y1 = H - 1;
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++)
            m[y * W + x] = 1;
}

static void build_positions(const Obj* objs, int n, float* p0, float* p1) {
    for (int i = 0; i < n; i++) {
        p0[i * 3] = objs[i].cx;
        p0[i * 3 + 1] = objs[i].cy;
        p0[i * 3 + 2] = objs[i].cz;
        p1[i * 3] = objs[i].cx + objs[i].vx;
        p1[i * 3 + 1] = objs[i].cy + objs[i].vy;
        p1[i * 3 + 2] = objs[i].cz + objs[i].vz;
    }
}

static float screen_motion(const float* p0, const float* p1, int i) {
    float ax, ay, bx, by;
    project(p0[i * 3], p0[i * 3 + 2], p0[i * 3 + 1], &ax, &ay);
    project(p1[i * 3], p1[i * 3 + 2], p1[i * 3 + 1], &bx, &by);
    return hypotf(bx - ax, by - ay);
}

/* shared analysis of two built buffers; prints stats, returns them */
typedef struct {
    int on_screen, over_threshold, n_contam, n_covered;
    int swept_hit, swept_total, touched, flips;
    int false_cull, false_visible, bystander_flips, axial_flips;
    int flips_without_contam;
} Stats;

static Stats analyze(const char* name, const Obj* objs, int n,
                     const float* p0, const float* p1, int verbose) {
    static float d0[W * H], d1[W * H];
    static int o0[W * H], o1[W * H];
    static unsigned char contaminated[W * H], swept[W * H];
    Stats s;
    memset(&s, 0, sizeof s);
    memset(contaminated, 0, sizeof contaminated);
    memset(swept, 0, sizeof swept);

    rasterize(objs, p0, n, d0, o0);       /* stale buffer: built last frame */
    rasterize(objs, p1, n, d1, o1);       /* fresh buffer: rebuilt this frame */

    float* pix = calloc((size_t)n, sizeof(float));
    for (int i = 0; i < n; i++) pix[i] = screen_motion(p0, p1, i);

    for (int i = 0; i < n; i++) {
        Rect r = box_rect(&objs[i], p1[i * 3], p1[i * 3 + 1], p1[i * 3 + 2]);
        if (r.x0 > r.x1) continue;
        s.on_screen++;
        if (pix[i] > 1.0f) s.over_threshold++;
    }

    /* contamination ground truth: texels whose owning object changed */
    for (int t = 0; t < W * H; t++) {
        if (o1[t] >= 0 || o0[t] >= 0) {
            s.n_covered++;
            if (o0[t] != o1[t]) { contaminated[t] = 1; s.n_contam++; }
        }
    }
    /* estimator: union of swept screen rects of *every* moving object.
       Sub-texel movers can still swap texel ownership at footprint edges, so
       gating on the one-texel threshold would lose recall; the threshold
       stays a per-object statistic, not part of this conservative screen.
       Dilation covers the coarse-level query footprint. */
    for (int i = 0; i < n; i++) {
        if (pix[i] <= 0.0f) continue;
        Rect ra = box_rect(&objs[i], p0[i * 3], p0[i * 3 + 1], p0[i * 3 + 2]);
        Rect rb = box_rect(&objs[i], p1[i * 3], p1[i * 3 + 1], p1[i * 3 + 2]);
        fill_rect(swept,
                  (ra.x0 < rb.x0 ? ra.x0 : rb.x0) - QUERY_DILATION,
                  (ra.y0 < rb.y0 ? ra.y0 : rb.y0) - QUERY_DILATION,
                  (ra.x1 > rb.x1 ? ra.x1 : rb.x1) + QUERY_DILATION,
                  (ra.y1 > rb.y1 ? ra.y1 : rb.y1) + QUERY_DILATION);
    }
    for (int t = 0; t < W * H; t++) {
        if (!swept[t]) continue;
        s.swept_total++;
        if (contaminated[t]) s.swept_hit++;
    }

    /* oracle: same box query against stale and fresh buffers */
    for (int i = 0; i < n; i++) {
        Rect r = box_rect(&objs[i], p1[i * 3], p1[i * 3 + 1], p1[i * 3 + 2]);
        if (r.x0 > r.x1) continue;
        int rect_contam = 0;
        for (int y = r.y0; y <= r.y1; y++)
            for (int x = r.x0; x <= r.x1; x++)
                if (contaminated[y * W + x]) rect_contam = 1;
        if (rect_contam) s.touched++;

        int v_fresh = query_visible(&objs[i], i, p1, d1, o1);
        int v_stale = query_visible(&objs[i], i, p1, d0, o0);
        if (v_fresh == v_stale) continue;
        s.flips++;
        if (v_stale == 0 && v_fresh == 1) s.false_cull++;   /* dangerous */
        else s.false_visible++;                              /* conservative */
        if (pix[i] <= 1.0f) s.bystander_flips++;
        if (!rect_contam) { s.axial_flips++; s.flips_without_contam++; }
    }
    free(pix);

    if (verbose) {
        printf("== %s ==\n", name);
        printf("on_screen_objects=%d\n", s.on_screen);
        printf("over_one_texel_pct=%.1f\n",
               100.0f * s.over_threshold / s.on_screen);
        printf("contam_texel_pct_screen=%.2f\n",
               100.0f * s.n_contam / (float)(W * H));
        printf("contam_texel_pct_covered=%.2f\n",
               100.0f * s.n_contam / (float)s.n_covered);
        printf("swept_screen_recall=%.2f swept_screen_precision=%.2f\n"
               "screen_covers_pct_of_buffer=%.2f\n",
               s.n_contam ? (float)s.swept_hit / s.n_contam : 1.0f,
               s.swept_total ? (float)s.swept_hit / s.swept_total : 1.0f,
               100.0f * s.swept_total / (W * H));
        printf("queries_touching_contam_pct=%.1f\n",
               100.0f * s.touched / (float)s.on_screen);
        printf("decision_flip_pct=%.1f\n",
               100.0f * s.flips / (float)s.on_screen);
        printf("false_cull=%d false_visible=%d\n",
               s.false_cull, s.false_visible);
        printf("bystander_flips=%d axial_only_flips=%d\n",
               s.bystander_flips, s.axial_flips);
    }
    return s;
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

/* hand-built scene: one small fast occluder crosses two static bystanders.
   B sits behind A's old position (stale buffer wrongly culls it);
   G sits behind A's new position (stale buffer has a hole there). */
static void run_adversarial(void) {
    Obj objs[3];
    memset(objs, 0, sizeof objs);
    /* A: fast mover, z=12, shifts ~26 texels in one frame */
    objs[0] = (Obj){ 0.0f, 0.0f, 12.0f, 0.6f, 0.6f, 0.6f, 3.0f, 0.0f, 0.0f };
    /* B: static, behind A's old footprint */
    objs[1] = (Obj){ 0.0f, 0.0f, 15.0f, 0.8f, 0.8f, 0.8f, 0, 0, 0 };
    /* G: static, screen-centered on A's destination (x differs from A's
       world x because projection depth differs), farther than A */
    objs[2] = (Obj){ 4.5f, 0.0f, 18.0f, 0.5f, 0.5f, 0.5f, 0, 0, 0 };

    float p0[9], p1[9];
    build_positions(objs, 3, p0, p1);

    static float d0[W * H], d1[W * H];
    static int o0[W * H], o1[W * H];
    rasterize(objs, p0, 3, d0, o0);
    rasterize(objs, p1, 3, d1, o1);

    int contam = 0;
    for (int t = 0; t < W * H; t++) if (o0[t] != o1[t]) contam++;

    int b_fresh = query_visible(&objs[1], 1, p1, d1, o1);
    int b_stale = query_visible(&objs[1], 1, p1, d0, o0);
    int g_fresh = query_visible(&objs[2], 2, p1, d1, o1);
    int g_stale = query_visible(&objs[2], 2, p1, d0, o0);

    printf("== adversarial ==\n");
    printf("mover_texels=%.1f bystander_b_texels=%.1f bystander_g_texels=%.1f\n",
           screen_motion(p0, p1, 0),
           screen_motion(p0, p1, 1),
           screen_motion(p0, p1, 2));
    printf("contaminated_texels=%d\n", contam);
    printf("B fresh=%d stale=%d (expect 1 then 0: false cull)\n", b_fresh, b_stale);
    printf("G fresh=%d stale=%d (expect 0 then 1: false visible)\n", g_fresh, g_stale);

    check("adv_mover_over_threshold", screen_motion(p0, p1, 0) > 1.0f);
    check("adv_bystanders_under_threshold",
          screen_motion(p0, p1, 1) == 0.0f &&
          screen_motion(p0, p1, 2) == 0.0f);
    check("adv_contamination_exists", contam > 0);
    check("adv_false_cull_of_static_bystander", b_fresh == 1 && b_stale == 0);
    check("adv_false_visible_through_stale_hole", g_fresh == 0 && g_stale == 1);
    Stats sa = analyze("adversarial_full_stats", objs, 3, p0, p1, 1);
    check("adv_all_flips_trace_to_contam", sa.flips_without_contam == 0);
}

static void run_profile(const char* name, float speed_scale, int zero_motion) {
    Obj objs[MAXN];
    float p0[MAXN * 3], p1[MAXN * 3];
    rng_state = 0x12345678u;

    for (int i = 0; i < MAXN; i++) {
        float z = 3.0f + rnd() * 57.0f;
        float spread = z * 0.55f;
        objs[i].cz = z;
        objs[i].cx = (rnd() * 2.0f - 1.0f) * spread;
        objs[i].cy = (rnd() * 2.0f - 1.0f) * spread * 0.7f;
        objs[i].hx = 0.3f + rnd() * 1.4f;
        objs[i].hy = 0.3f + rnd() * 1.4f;
        objs[i].hz = 0.3f + rnd() * 1.0f;
        /* target screen velocity in texels/frame: most objects slow,
           a 12% tail designed to cross the one-texel threshold */
        float target_px = (rnd() < 0.12f) ? 2.0f + rnd() * 4.0f
                                          : rnd() * 0.9f;
        float world_lat = target_px * z / FOCAL;     /* invert u = f*x/z */
        float ang = rnd() * 6.2831853f;
        objs[i].vx = cosf(ang) * world_lat;
        objs[i].vy = sinf(ang) * world_lat;
        objs[i].vz = (rnd() * 2.0f - 1.0f) * world_lat * 0.5f;
    }
    if (zero_motion) {
        for (int i = 0; i < MAXN; i++)
            objs[i].vx = objs[i].vy = objs[i].vz = 0.0f;
    } else if (speed_scale != 1.0f) {
        for (int i = 0; i < MAXN; i++) {
            objs[i].vx *= speed_scale; objs[i].vy *= speed_scale;
            objs[i].vz *= speed_scale;
        }
    }
    build_positions(objs, MAXN, p0, p1);
    Stats s = analyze(name, objs, MAXN, p0, p1, 1);
    /* a screening region must never miss a contaminated texel */
    check("swept_screen_recall_one",
          s.n_contam == 0 || s.swept_hit == s.n_contam);
    check("flips_trace_to_contam", s.flips_without_contam == 0);
    if (zero_motion) check("static_has_no_flip", s.flips == 0);
}

int main(void) {
    /* structural sanity of the one-texel threshold formula itself */
    float z = 20.0f, g = z / FOCAL;            /* world size of one texel */
    float u = FOCAL * g / z;                   /* project it back */
    check("texel_threshold_roundtrip", fabsf(u - 1.0f) < 1e-5f);
    check("texel_grows_with_depth", (40.0f / FOCAL) > g);

    run_adversarial();
    run_profile("static_control", 1.0f, 1);
    run_profile("slow_scene", 0.4f, 0);
    run_profile("mixed_scene", 1.0f, 0);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
