
/* smallobj: cull-or-draw policy for sub-texel objects against a Hi-Z level.
 *
 * model: an object of screen side s is tested against a level of texel side
 * t, r = s/t. a wrong cull needs two things at once:
 *   1. the object sits half-exposed at an occluder silhouette (prob P_EDGE)
 *   2. its exposed half stays inside the texel that holds the silhouette,
 *      so that texel's min depth is the occluder's and the conservative
 *      test answers "occluded" although half of the object shows.
 * the silhouette crosses the texel at a uniform position, the exposed half
 * reaches s/2 past it, the texel reaches t/2 on average -> the exposed half
 * is confined with probability 1 - r/2, and always escapes once r >= 2.
 * so eps(r) = max(0, 1 - r/2): linear in r, rising as r drops below 1
 * (equivalently: linear rise in the texel/object ratio t/s).
 */
#include <stdio.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* scene/policy parameters */
#define N_OBJ    100000.0 /* small objects in view                      */
#define SZ_MU    (-0.6931471805599453) /* lognormal median size 0.5 texel (finest level) */
#define SZ_SIGMA 1.0      /* lognormal sigma                            */
#define P_EDGE   0.1      /* fraction of small objects half-exposed at a silhouette */
#define Q_OCCL   0.6      /* fraction of small objects actually occluded */
#define C_TEST   1.0      /* cost of one Hi-Z query (base level)        */
#define C_DRAW   4.0      /* cost of drawing one small object           */
#define C_MISS   50.0     /* penalty weight of one wrong cull           */
#define EPS_ACC  0.01     /* acceptable per-object miss rate            */
#define N_MAX    95000.0  /* budget cap on draw-directly objects        */

/* conditional wrong-cull probability of a half-exposed object */
static double eps(double r) {
    if (r <= 0.0) return 1.0;
    if (r >= 2.0) return 0.0;
    return 1.0 - r * 0.5;
}

/* lognormal cdf of object size, in finest-level texels */
static double size_cdf(double s) {
    if (s <= 0.0) return 0.0;
    return 0.5 * (1.0 + erf((log(s) - SZ_MU) / (SZ_SIGMA * sqrt(2.0))));
}

/* r0 from the miss budget: cull only if P_EDGE*eps(r) <= EPS_ACC */
static double threshold_r0(void) {
    double e = EPS_ACC / P_EDGE;
    if (e >= 1.0) return 0.0;
    return 2.0 * (1.0 - e);
}

/* E[eps(r) * 1(r >= r0)] under the size distribution; r = s / 2^level */
static double expected_miss(double r0, int level) {
    double scale = ldexp(1.0, level);
    double lo = r0 * scale, hi = 2.0 * scale;
    if (lo >= hi) return 0.0;
    int n = 4096;
    double h = (hi - lo) / n, sum = 0.0;
    for (int i = 0; i <= n; i++) {
        double s = lo + i * h;
        double f = exp(-0.5 * pow((log(s) - SZ_MU) / SZ_SIGMA, 2.0)) /
                   (s * SZ_SIGMA * sqrt(2.0 * M_PI));
        double w = (i == 0 || i == n) ? 0.5 : 1.0;
        sum += w * eps(s / scale) * f;
    }
    return sum * h;
}

/* objects drawn without testing: r < r0  <=>  s < r0 * 2^level */
static double cap_needed(double r0, int level) {
    return N_OBJ * size_cdf(r0 * ldexp(1.0, level));
}

/* total cost: draw-direct bucket + tested bucket + miss penalty.
   a finer level doubles the query cost (4x texels over the same rect,
   amortized to ~2x per touched object). */
static double total_cost(double r0, int level) {
    double f = size_cdf(r0 * ldexp(1.0, level));
    double c_test = C_TEST * ldexp(1.0, -level + 1); /* level 1 is the base */
    return N_OBJ * (f * C_DRAW
         + (1.0 - f) * (c_test + (1.0 - Q_OCCL) * C_DRAW)
         + P_EDGE * C_MISS * expected_miss(r0, level));
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

int main(void) {
    /* tier report: conditional wrong-cull rate at three ratios */
    printf("-- error tiers (conditional on half-exposed) --\n");
    double tiers[3] = {0.25, 0.5, 1.0};
    for (int i = 0; i < 3; i++)
        printf("r=%.2f eps=%.3f miss_per_obj=%.4f\n",
               tiers[i], eps(tiers[i]), P_EDGE * eps(tiers[i]));

    double r0 = threshold_r0();
    printf("-- policy --\n");
    printf("r0=%.3f (cull only r>=%.3f, draw smaller directly)\n", r0, r0);

    /* coupling curve at the base level (level 1): x = r0, y = cap, cost */
    printf("-- curve: r0 -> cap_needed, total_cost (base level) --\n");
    double rs[7] = {0.5, 0.75, 1.0, 1.25, 1.5, 1.8, 3.0};
    double best_c = 1e30, best_r = 0.0;
    for (int i = 0; i < 7; i++) {
        double c = total_cost(rs[i], 1);
        printf("r0=%.2f cap=%.0f cost=%.0f\n", rs[i], cap_needed(rs[i], 1), c);
        if (c < best_c) { best_c = c; best_r = rs[i]; }
    }
    printf("cost_min_at_r0=%.2f\n", best_r);

    /* cap overflow at the budget-derived r0 -> drop one level finer */
    printf("-- cap overflow handling --\n");
    double cap_base = cap_needed(r0, 1);
    printf("cap_at_r0_base=%.0f n_max=%.0f overflow=%d\n",
           cap_base, N_MAX, cap_base > N_MAX);
    double cap_fine = cap_needed(r0, 0);
    printf("finer_level: cap=%.0f cost_base=%.0f cost_finer=%.0f\n",
           cap_fine, total_cost(r0, 1), total_cost(r0, 0));

    /* self checks */
    check("eps_falls_in_r", eps(0.25) > eps(0.5) && eps(0.5) > eps(1.0));
    check("eps_zero_at_2", eps(2.0) == 0.0 && eps(3.0) == 0.0);
    check("eps_one_at_0", eps(0.0) == 1.0);
    check("r0_matches_budget", fabs(P_EDGE * eps(r0) - EPS_ACC) < 1e-9);
    check("cdf_monotone", size_cdf(1.0) < size_cdf(2.0));
    check("cap_grows_with_r0", cap_needed(1.0, 1) < cap_needed(1.8, 1));
    check("finer_shrinks_cap", cap_fine < cap_base);
    check("finer_fits_budget", cap_fine <= N_MAX);
    check("cost_min_interior", best_r > 0.5 && best_r < 3.0);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
