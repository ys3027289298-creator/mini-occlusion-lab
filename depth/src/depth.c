/* depth: depth-precision budget for a fixed-point perspective depth buffer.
 *
 * One question: for a given near/far pair and depth bit count, at what
 * distance does the buffer stop resolving a surface pair the player can
 * actually see, and does that distance fall inside the range that still holds
 * geometry?
 *
 * Incident this guards: near 0.1 -> 0.05 and far 1000 -> 2000 shipped together.
 * Each half of that change stayed under budget on its own. The two multiplied
 * through (1/n - 1/f) and pushed the safe distance below the new far plane.
 * Review waved it through because the value looked like a visual setting.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---- exact depth resolution ----------------------------------------------
 *
 * For window depth d(z) = (f/(f-n))*(1 - n/z):
 *
 *     dz/dd = z^2 * (f-n)/(f*n) = z^2 * (1/n - 1/f)
 *
 * One stored step q = 2^-bits therefore spans this many world units at z:
 *
 *     Dz(z) = q * z^2 * (1/n - 1/f)
 *
 * Exact for the mapping, not an approximation. With f >> n it is q*z^2/n, so
 * the worst-case resolution at the far plane is q*f^2/n: precision scales like
 * n/f^2, which is the budget below evaluated where it actually binds.
 */
static double depth_resolution(double z, double n, double f, int bits) {
    double q = ldexp(1.0, -bits);
    return q * z * z * (1.0 / n - 1.0 / f);
}

/* z^2 grows faster than everything that could cancel it, so the worst case
 * over [near, far] is always at z = far. */
static double worst_resolution(double n, double f, int bits) {
    return depth_resolution(f, n, f, bits);
}

/* ---- projected size -------------------------------------------------------
 *
 * World separation that projects to `px` pixels at distance z. Inverse of
 * lod::projected_pixels: keep the two formulas in sync.
 */
static double world_per_pixel(double z, double fov_y, int screen_h) {
    return 2.0 * z * tan(fov_y * 0.5) / (double)screen_h;
}

/* ---- the executable check -------------------------------------------------
 *
 * Safe iff, at the worst distance, one depth step is no larger than the world
 * separation that still projects to `min_pixels`. If a step is coarser than
 * that, two surfaces distinguishable in silhouette can share a stored depth
 * and interpenetrate.
 *
 *     Dz(z) <= min_pixels * world_per_pixel(z)
 *  => q * z^2 * (1/n - 1/f) <= min_pixels * 2*z*tan(fov/2) / H
 *  => z <= M / (1/n - 1/f),        M = min_pixels*2*tan(fov/2) / (H*q)
 *
 * Because Dz grows like z^2 and the pixel-finest separation grows like z, the
 * ratio is monotone and testing z = far is sufficient.
 */
typedef struct {
    double near_z, far_z;
    int    depth_bits;
    double fov_y_rad;
    int    screen_h;
    double min_pixels;
} depth_budget;

/* M in the derivation above. */
static double budget_slack(const depth_budget *b) {
    double q = ldexp(1.0, -b->depth_bits);
    return b->min_pixels * 2.0 * tan(b->fov_y_rad * 0.5)
           / ((double)b->screen_h * q);
}

/* Largest z that resolves `min_pixels`; above it, depth steps win. */
static double safe_distance(const depth_budget *b) {
    double k = 1.0 / b->near_z - 1.0 / b->far_z;
    if (!(k > 0.0)) return INFINITY;
    return budget_slack(b) / k;
}

/* 1 = safe. Bad input fails closed. */
static int depth_budget_ok(const depth_budget *b, char *why, int why_n) {
    if (!b || b->near_z <= 0.0 || b->far_z <= b->near_z ||
        b->depth_bits <= 0 || b->depth_bits > 32 ||
        b->fov_y_rad <= 0.0 || b->screen_h <= 0 || b->min_pixels <= 0.0) {
        if (why && why_n > 0) snprintf(why, (size_t)why_n, "FAIL: bad config");
        return 0;
    }
    double zd = safe_distance(b);
    int ok = (zd >= b->far_z);
    if (why && why_n > 0) {
        snprintf(why, (size_t)why_n,
                 "%s: safe to %.0f m, far %.0f m "
                 "(near=%.4f, %d-bit, %.1fpx floor, step@far=%.2f m>%.2f m allowed)",
                 ok ? "PASS" : "FAIL", zd, b->far_z, b->near_z,
                 b->depth_bits, b->min_pixels,
                 worst_resolution(b->near_z, b->far_z, b->depth_bits),
                 b->min_pixels * world_per_pixel(b->far_z, b->fov_y_rad, b->screen_h));
    }
    return ok;
}

/* Largest far plane that fits the budget for a fixed near plane.
 * f/n - 1 <= M  =>  f <= n*(M+1). */
static double max_safe_far(double near_z, int bits, double fov, int screen_h,
                           double min_px) {
    depth_budget b = { near_z, near_z * 2.0, bits, fov, screen_h, min_px };
    return near_z * (budget_slack(&b) + 1.0);
}

/* Smallest near plane that fits the budget for a fixed far plane.
 * 1/n - 1/f <= M/f  =>  n >= f/(M+1). */
static double min_safe_near(double far_z, int bits, double fov, int screen_h,
                            double min_px) {
    depth_budget b = { far_z * 0.5, far_z, bits, fov, screen_h, min_px };
    return far_z / (budget_slack(&b) + 1.0);
}

/* ---- CLI: check one real config -------------------------------------------
 *
 *   ./depth check <near> <far> [bits] [fov_deg] [screen_h] [min_px]
 *
 * Exit 0 = safe, 1 = violation, 2 = usage. Wire this into CI with the values
 * the build actually ships: a near/far change then fails the build instead of
 * a gray rollout. Defaults are the 1080p / 60deg / 24-bit / 2px policy.
 */
static int run_cli(int argc, char **argv) {
    if (argc < 4) {
        fprintf(stderr,
                "usage: %s check <near> <far> [bits=24] [fov_deg=60] "
                "[screen_h=1080] [min_px=2]\n", argv[0]);
        return 2;
    }
    depth_budget b;
    b.near_z     = atof(argv[2]);
    b.far_z      = atof(argv[3]);
    b.depth_bits = argc > 4 ? atoi(argv[4]) : 24;
    b.fov_y_rad  = (argc > 5 ? atof(argv[5]) : 60.0) * M_PI / 180.0;
    b.screen_h   = argc > 6 ? atoi(argv[6]) : 1080;
    b.min_pixels = argc > 7 ? atof(argv[7]) : 2.0;

    char why[256];
    int ok = depth_budget_ok(&b, why, (int)sizeof why);
    printf("%s\n", why);
    return ok ? 0 : 1;
}

/* ---- self tests ------------------------------------------------------------ */

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

static depth_budget mk(double n, double f, int bits, double fov,
                       int screen_h, double min_px) {
    depth_budget b = { n, f, bits, fov, screen_h, min_px };
    return b;
}

/* Evaluate a config by value and report name=pass/fail. */
static int verdict(const char *name, depth_budget b, int expect) {
    char msg[256];
    int got = depth_budget_ok(&b, msg, (int)sizeof msg);
    printf("%s=%d\n", name, got ? 1 : 0);
    if (got != expect) {
        printf("  expected %d, got %d (%s)\n", expect, got, msg);
        failures++;
        return 0;
    }
    return 1;
}

int main(int argc, char **argv) {
    if (argc > 1 && strcmp(argv[1], "check") == 0) return run_cli(argc, argv);

    const int    bits     = 24;
    const double fov      = 1.0471975511965976;   /* 60 deg */
    const int    screen   = 1080;
    const double floor_px = 2.0;

    /* resolution at the near plane is n*(1 - n/f), not zero; it grows like z^2
     * from there. The closed-form spot check pins the constant. */
    check("res_at_near_is_n_times_k",
          fabs(depth_resolution(0.05, 0.05, 2000.0, bits)
               - ldexp(1.0, -bits) * 0.05 * (1.0 - 0.05 / 2000.0)) < 1e-15);
    check("res_grows_with_z",
          depth_resolution(10.0, 0.05, 2000.0, bits) <
          depth_resolution(1000.0, 0.05, 2000.0, bits));
    check("res_matches_closed_form",
          fabs(depth_resolution(500.0, 0.05, 2000.0, bits)
               - ldexp(1.0, -bits) * 250000.0 * (1.0 / 0.05 - 1.0 / 2000.0)) < 1e-9);

    /* each parameter in the correct direction */
    check("larger_near_helps",
          worst_resolution(0.1, 1000.0, bits) < worst_resolution(0.05, 1000.0, bits));
    check("larger_far_hurts",
          worst_resolution(0.1, 2000.0, bits) > worst_resolution(0.1, 1000.0, bits));
    check("more_bits_help",
          worst_resolution(0.1, 1000.0, 32) < worst_resolution(0.1, 1000.0, 24));

    /* THE INCIDENT, on the real numbers. */
    check("old_0.1_1000_passes",      verdict("old_0.1_1000",      mk(0.1,  1000.0, bits, fov, screen, floor_px), 1));
    check("incident_0.05_2000_fails", verdict("incident_0.05_2000", mk(0.05, 2000.0, bits, fov, screen, floor_px), 0));

    /* Each half was fine on its own: the reason review saw nothing. */
    check("near_only_0.05_1000_passes", verdict("near_only_0.05_1000", mk(0.05, 1000.0, bits, fov, screen, floor_px), 1));
    check("far_only_0.1_2000_passes",   verdict("far_only_0.1_2000",   mk(0.1,  2000.0, bits, fov, screen, floor_px), 1));

    /* and the safe distance shows the combined pair going under the far plane */
    check("incident_safe_dist_below_far",
          safe_distance(&(depth_budget){ 0.05, 2000.0, bits, fov, screen, floor_px }) < 2000.0);
    check("old_safe_dist_above_far",
          safe_distance(&(depth_budget){ 0.1, 1000.0, bits, fov, screen, floor_px }) > 1000.0);

    /* the budget yields guards in both directions */
    double far_ceiling = max_safe_far(0.05, bits, fov, screen, floor_px);
    check("near_0.05_caps_far_under_2000",
          far_ceiling > 1700.0 && far_ceiling < 2000.0);       /* ~1794 m */

    double near_floor = min_safe_near(2000.0, bits, fov, screen, floor_px);
    check("far_2000_needs_near_above_0.05",
          near_floor > 0.05 && near_floor < 0.06);             /* ~0.0556 */

    /* and honoring the near floor makes far = 2000 legal again */
    check("near_floor_makes_far_2000_pass",
          verdict("near_floor_far_2000", mk(near_floor * 1.01, 2000.0, bits, fov, screen, floor_px), 1));

    /* The floor is a policy choice, not physics: it is the finest projected
     * size we promise to resolve. Smaller = stricter. Show both directions so
     * the knob is explicit — at 0.5px even the old pair fails, at 4px even the
     * incident pair passes. The incident is a violation *at this floor*, which
     * is exactly the decision that must be reviewed. */
    check("stricter_floor_0.5px_rejects_old",
          verdict("floor_0.5_old", mk(0.1, 1000.0, bits, fov, screen, 0.5), 0));
    check("looser_floor_4px_lets_incident_pass",
          verdict("floor_4_incident", mk(0.05, 2000.0, bits, fov, screen, 4.0), 1));

    /* bad input fails closed. */
    check("bad_near_rejected",    verdict("bad_near",   mk(0.0,   1000.0, bits, fov, screen, floor_px), 0));
    check("near_ge_far_rejected", verdict("near_ge_far", mk(100.0, 100.0,  bits, fov, screen, floor_px), 0));
    check("bad_bits_rejected",    verdict("bad_bits",   mk(0.05,  2000.0, 0,    fov, screen, floor_px), 0));
    check("null_rejected",        depth_budget_ok(NULL, NULL, 0) == 0);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
