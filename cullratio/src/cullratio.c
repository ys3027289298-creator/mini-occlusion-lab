/* cullratio: how much of the culling rate comes from the occluder fraction
 * inside the frustum, and how that fraction depends on camera view.
 *
 * Model: camera at the origin, an opaque plane wall at x = d (the half-space
 * x > d is hidden), view axis yawed by psi away from the wall plane:
 *   psi = 0    : looking parallel to the wall (walking along it)
 *   psi = +90  : looking straight into the wall
 *   psi = -90  : looking away from the wall
 * Occludees are uniform in a ball of radius R = 1 around the camera, so a
 * point at distance z along a ray is behind the wall with probability
 *   max(0, 1 - (d / (gx * R))^3)
 * where gx is the cosine between the ray and the wall normal.
 *
 * f_solid  = fraction of the frustum SOLID ANGLE whose rays reach the wall.
 *            This is the occluder fraction that matters for object counts.
 * f_screen = fraction of screen pixels covered by the wall (closed form).
 * C        = culling rate = solid-angle average of the probability above,
 *            i.e. the fraction of volume-uniform occludees the wall hides.
 *
 * Solid angle is the right weight: occludees uniform in a volume give the same
 * expected count per unit solid angle in every direction.
 */
#include <stdio.h>
#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846
#define ASPECT (16.0 / 9.0)
#define RAD(deg) ((deg) * PI / 180.0)

static double tan_hfov(double hfov_deg) { return tan(RAD(hfov_deg) * 0.5); }
static double tan_vfov(double hfov_deg) { return tan_hfov(hfov_deg) / ASPECT; }

/* A square wall of half-size L at distance d fills the whole frustum when the
 * camera faces it iff L/d exceeds both half-FOV tangents. This is the realistic
 * "hugging the wall" condition; an infinite plane is an idealization. */
static int finite_wall_fills(double L, double d, double hfov_deg) {
    return L / d >= tan_hfov(hfov_deg) && L / d >= tan_vfov(hfov_deg);
}

/* Fraction of the screen whose rays go into the wall half-space.
 * A plane through the camera images to a vertical line at
 * u* = -tan(psi)/tan(hfov/2); screen fraction is linear in u. */
static double f_screen(double hfov_deg, double psi_deg) {
    double t = tan(RAD(psi_deg)) / tan_hfov(hfov_deg);
    double f = 0.5 + 0.5 * t;
    if (f < 0.0) f = 0.0;
    if (f > 1.0) f = 1.0;
    return f;
}

/* Solid-angle fraction of the frustum that reaches the wall. */
static double f_solid(double hfov_deg, double psi_deg, int n) {
    double tx = tan_hfov(hfov_deg), ty = tan_vfov(hfov_deg);
    double cp = cos(RAD(psi_deg)), sp = sin(RAD(psi_deg));
    double cov = 0.0, tot = 0.0;
    for (int i = 0; i < n; i++) {
        double u = -1.0 + (2.0 * i + 1.0) / n, xc = u * tx;
        for (int j = 0; j < n; j++) {
            double w = -1.0 + (2.0 * j + 1.0) / n, yc = w * ty;
            double den = 1.0 + xc * xc + yc * yc;
            double domega = (tx * ty) / (den * sqrt(den));
            double gx = (sp + xc * cp) / sqrt(den);
            tot += domega;
            if (gx > 0.0) cov += domega;
        }
    }
    return cov / tot;
}

/* Culling rate: expected fraction of volume-uniform occludees hidden by a
 * wall at distance d (units of scene radius R = 1). */
static double cull_rate(double hfov_deg, double psi_deg, double d, int n) {
    double tx = tan_hfov(hfov_deg), ty = tan_vfov(hfov_deg);
    double cp = cos(RAD(psi_deg)), sp = sin(RAD(psi_deg));
    double num = 0.0, tot = 0.0;
    for (int i = 0; i < n; i++) {
        double u = -1.0 + (2.0 * i + 1.0) / n, xc = u * tx;
        for (int j = 0; j < n; j++) {
            double w = -1.0 + (2.0 * j + 1.0) / n, yc = w * ty;
            double den = 1.0 + xc * xc + yc * yc;
            double domega = (tx * ty) / (den * sqrt(den));
            double gx = (sp + xc * cp) / sqrt(den);
            tot += domega;
            if (gx <= 0.0) continue;          /* ray never reaches wall */
            double z = d / gx;                /* wall hit distance / R */
            if (z < 1.0) num += domega * (1.0 - z * z * z);
        }
    }
    return num / tot;
}

/* Culling rate for a corridor: two parallel walls at x = +-d, looking along
 * the corridor (psi = 0). Every ray eventually meets one of the two walls, so
 * angular coverage is 1; what limits culling is depth alone. */
static double corridor_cull(double hfov_deg, double d, int n) {
    double tx = tan_hfov(hfov_deg), ty = tan_vfov(hfov_deg);
    double num = 0.0, tot = 0.0;
    for (int i = 0; i < n; i++) {
        double u = -1.0 + (2.0 * i + 1.0) / n, xc = u * tx;
        for (int j = 0; j < n; j++) {
            double w = -1.0 + (2.0 * j + 1.0) / n, yc = w * ty;
            double den = 1.0 + xc * xc + yc * yc;
            double domega = (tx * ty) / (den * sqrt(den));
            double gx = fabs(xc) / sqrt(den);   /* |ray . wall normal| */
            tot += domega;
            if (gx <= 1e-12) continue;
            double z = d / gx;
            if (z < 1.0) num += domega * (1.0 - z * z * z);
        }
    }
    return num / tot;
}


static double cull_rate_mc(double hfov_deg, double psi_deg, double d, long n, unsigned seed) {
    double tx = tan_hfov(hfov_deg), ty = tan_vfov(hfov_deg);
    double cp = cos(RAD(psi_deg)), sp = sin(RAD(psi_deg));
    unsigned s = seed ? seed : 1u;
    long inside = 0, hidden = 0;
#define RAND() (2.0 * (double)((s = s * 1664525u + 1013904223u) >> 8) / 16777216.0 - 1.0)
    while (inside < n) {
        double a = RAND(), b = RAND(), c = RAND();
        if (a * a + b * b + c * c > 1.0) continue;
        double zv = a * sp + c * cp;            /* dot with view axis */
        if (zv <= 0.0) continue;
        double xr = a * cp - c * sp;            /* dot with right */
        if (fabs(xr) > tx * zv || fabs(b) > ty * zv) continue;  /* outside frustum */
        inside++;
        if (a > d) hidden++;
    }
#undef RAND
    return (double)hidden / (double)inside;
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}
static int close_to(double a, double b, double tol) { return fabs(a - b) <= tol; }

static void report(void) {
    const int Q = 240;
    double hfovs[] = { 60, 90, 120 };
    printf("\nf_solid: fraction of frustum solid angle reaching the wall\n");
    printf("(aspect 16:9; psi=0 parallel, +90 into wall, -90 away)\n");
    printf("%6s", "psi");
    for (unsigned k = 0; k < sizeof hfovs / sizeof *hfovs; k++) printf("  hfov%3.0f", hfovs[k]);
    printf("\n");
    for (int psi = -90; psi <= 90; psi += 15) {
        printf("%6d", psi);
        for (unsigned k = 0; k < sizeof hfovs / sizeof *hfovs; k++)
            printf("  %7.3f", f_solid(hfovs[k], psi, Q));
        printf("\n");
    }

    printf("\ncull rate C(d): wall at distance d, scene radius R=1, hfov=90\n");
    double dcols[] = { 0.01, 0.05, 0.10, 0.20, 0.40 };
    printf("%6s", "psi");
    for (unsigned k = 0; k < sizeof dcols / sizeof *dcols; k++)
        printf("  d=%.2f", dcols[k]);
    printf("\n");
    for (int psi = -90; psi <= 90; psi += 15) {
        printf("%6d", psi);
        for (unsigned k = 0; k < sizeof dcols / sizeof *dcols; k++)
            printf("  %6.3f", cull_rate(90.0, psi, dcols[k], Q));
        printf("\n");
    }

    printf("\nsame wall, same scene: C(psi)/C(psi=0) at d=0.02R (near the wall)\n");
    printf("%6s  %8s  %8s  %8s\n", "psi", "hfov60", "hfov90", "hfov120");
    for (int psi = -45; psi <= 90; psi += 15) {
        printf("%6d", psi);
        for (unsigned k = 0; k < sizeof hfovs / sizeof *hfovs; k++) {
            double base = cull_rate(hfovs[k], 0.0, 0.02, Q);
            double cur = cull_rate(hfovs[k], psi, 0.02, Q);
            printf("  %8.2f", base > 1e-9 ? cur / base : 0.0);
        }
        printf("\n");
    }

    printf("\nmultiple from depth alone, psi=90 (fully facing wall), hfov=90\n");
    double base = cull_rate(90.0, 90.0, 0.05, Q);
    double ds[] = { 0.05, 0.1, 0.2, 0.4, 0.6, 0.8 };
    for (unsigned k = 0; k < sizeof ds / sizeof *ds; k++) {
        double c = cull_rate(90.0, 90.0, ds[k], Q);
        printf("  d=%.2fR  C=%.3f  vs d=0.05R: x%.2f\n", ds[k], c, base / (c > 1e-9 ? c : 1e-9));
    }

    printf("\ncorridor (two walls, looking along it): C(d), hfov=90\n");
    for (unsigned k = 0; k < sizeof ds / sizeof *ds; k++)
        printf("  d=%.2fR  C=%.3f\n", ds[k], corridor_cull(90.0, ds[k], Q));

    printf("\nfinite wall fills the frustum iff L/d >= tan(hfov/2)\n");
    printf("  hfov   need L/d (h)   need L/d (v)\n");
    double hh[] = { 60, 90, 120 };
    for (unsigned k = 0; k < sizeof hh / sizeof *hh; k++)
        printf("  %3.0f    %8.3f       %8.3f\n",
               hh[k], tan_hfov(hh[k]), tan_vfov(hh[k]));

    printf("\ncorridor at d=0.1R vs open view (single wall away, psi=-90):\n");
    for (unsigned k = 0; k < sizeof hfovs / sizeof *hfovs; k++)
        printf("  hfov%3.0f  corridor C=%.3f  open C=%.3f\n",
               hfovs[k], corridor_cull(hfovs[k], 0.1, Q), cull_rate(hfovs[k], -90.0, 0.1, Q));
}

int main(int argc, char** argv) {
    if (argc > 1 && strcmp(argv[1], "--report") == 0) {
        report();
        return 0;
    }
    const int Q = 160;   /* even, so midpoint sampling straddles the u=0 seam */

    /* closed forms at the canonical orientations */
    check("f_screen_parallel", close_to(f_screen(90.0, 0.0), 0.5, 1e-12));
    check("f_screen_into_wall", close_to(f_screen(90.0, 90.0), 1.0, 1e-12));
    check("f_screen_away", close_to(f_screen(90.0, -90.0), 0.0, 1e-12));
    check("f_screen_symmetry", close_to(f_screen(90.0, 20.0) + f_screen(90.0, -20.0), 1.0, 1e-12));
    /* wider fov -> the wall edge sits closer to screen center, so at the same
     * psi the wall covers a smaller fraction (it reaches half at a steeper psi) */
    check("f_screen_wider_less_at_same_psi",
          f_screen(120.0, 30.0) < f_screen(60.0, 30.0));

    /* numerical solid angle agrees with the closed form */
    check("f_solid_parallel_halfish", close_to(f_solid(90.0, 0.0, Q), 0.5, 1e-6));
    check("f_solid_into_wall", close_to(f_solid(90.0, 90.0, Q), 1.0, 1e-12));
    check("f_solid_away", close_to(f_solid(90.0, -90.0, Q), 0.0, 1e-12));

    /* culling-rate limits */
    check("hug_culls_all", cull_rate(90.0, 90.0, 0.0, Q) > 0.999);
    check("far_wall_culls_none", cull_rate(90.0, 90.0, 1.0, Q) < 1e-12);
    check("away_from_wall_culls_none", cull_rate(90.0, -90.0, 0.05, Q) < 1e-12);
    check("cull_monotonic_in_psi",
          cull_rate(90.0, 15.0, 0.2, Q) > cull_rate(90.0, 0.0, 0.2, Q) &&
          cull_rate(90.0, 0.0, 0.2, Q) > cull_rate(90.0, -15.0, 0.2, Q));

    /* depth factor: even full angular coverage decays as (d/R)^3 */
    check("depth_factor_decays",
          cull_rate(90.0, 90.0, 0.2, Q) > 0.98 &&
          cull_rate(90.0, 90.0, 0.5, Q) < 0.85);

    /* Monte Carlo cross-check of the quadrature */
    check("mc_matches_quadrature",
          close_to(cull_rate(90.0, 30.0, 0.2, Q),
                   cull_rate_mc(90.0, 30.0, 0.2, 300000, 12345u), 0.01));

    /* the single-wall invariant: looking parallel to the wall, the wall always
     * fills exactly half the frustum solid angle, whatever the fov/aspect */
    check("parallel_wall_is_half", close_to(f_solid(90.0, 0.0, Q), 0.5, 1e-9) &&
                                   close_to(f_solid(60.0, 0.0, Q), 0.5, 1e-9) &&
                                   close_to(f_solid(120.0, 0.0, Q), 0.5, 1e-9));

    /* corridor: near-wall culls nearly everything; the far end decays */
    check("corridor_near_culls_most", corridor_cull(90.0, 0.01, Q) > 0.95);
    check("corridor_decays_with_distance",
          corridor_cull(90.0, 0.05, Q) > corridor_cull(90.0, 0.4, Q));

    /* finite wall: full coverage needs L/d >= tan(hfov/2); at hfov 90 that is
     * L >= d, so a 4 m square wall must be within 4 m to fill a 90 deg view */
    check("finite_fill_needs_L_ge_d_at_90",
          !finite_wall_fills(1.0, 1.2, 90.0) && finite_wall_fills(1.0, 0.9, 90.0));
    check("finite_wider_fov_needs_closer",
          !finite_wall_fills(1.0, 0.9, 120.0) && finite_wall_fills(1.0, 0.9, 60.0));

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
