
/* depth: the depth-buffer number format is constrained, but the two usual
   statements of why need care.

   C1 (query). HZB reduces with min over stored codes and the query compares
   stored codes. That equals a min/comparison over depths iff the encoder
   w: z -> code is monotone. unorm, forward float, reverse float, log and
   linear-z are all monotone, so C1 rules out no format. What it does do is
   set the query's error equal to the format's depth step at the compared
   depth: the query inherits C2's allocation, it does not add a constraint.

   C2 (allocation). With s = f(z-n)/((f-n)z) and J = ds/dz = fn/((f-n)z^2),
   a format whose code step at stored value w(z) is d(w) has depth step
       Dz(z) = d(w(z)) / |dw/dz|.
   The projection is what forces the issue: J varies by r^2 = (f/n)^2 over
   [n,f]. A uniform grid in s (unorm) is uniform in 1/z, so
       Dz_unorm(z) = K(z)/B = (f-n)z^2/(fn B),   K = 1/J,
   which is r times too coarse at f and r times too fine at n. "Matching the
   projection" therefore means inheriting that z^2 allocation, and that is the
   near/far imbalance, not a cure for it.

   The target that matters is the error metric:
       uniform absolute  eps = (f-n)/B    -> grid uniform in z
       uniform relative  eps = z/B        -> grid uniform in log z
   A uniform grid can meet only one, since one metric's optimum is the other's
   r-times-worst. The formats:
       linear-z  : exact on absolute,     r too coarse on relative (near n)
       log(z)    : exact on relative,     ln r too coarse on absolute
       unorm     : r too coarse at f on both metrics
       float fwd : unorm, one more bit lost in the top binade
       float rev : stores u = 1-s (affine in 1/z). Float's relative spacing in
                   u gives Dz_rev(z) = 2^{-(b-1)} z(f-z)/f: relative error
                   <= 2^{-(b-1)} everywhere, absolute error within 2x of
                   optimal -- no r term at all.
   Reverse-Z is not "float is nonlinear and loses far precision"; it is the one
   format within 2x of optimal on *both* metrics. Reversal alone does nothing
   (a uniform grid in u is identical to unorm, hence FMT_UNORM_REV below); it
   is float's geometric spacing in u that turns 1/z into z(f-z).

   Condition (M): a format meets target eps on all of [n,f] iff
       d(w(z)) / |dw/dz| <= eps(z)   for all z in [n,f],
   and it is *matched* when the bound is tight at both ends. C1 makes the
   query error equal d/|dw/dz|, so (M) is simultaneously the storage
   requirement and the query-accuracy requirement. */
#include <stdio.h>
#include <math.h>

typedef enum {
    FMT_UNORM = 0,      /* uniform fixed point in s */
    FMT_UNORM_REV,      /* uniform fixed point in u = 1-s (reversal, no gain) */
    FMT_FLOAT_FWD,      /* float in s */
    FMT_FLOAT_REV,      /* float in u = 1-s, produced by the reversed matrix */
    FMT_LOG,            /* log(z) */
    FMT_LINEAR_Z,       /* linear in z (custom encode/decode) */
    FMT_COUNT
} DepthFmt;

static const char* fmt_name[FMT_COUNT] = {
    "unorm", "unorm_rev", "float_fwd", "float_rev", "log", "linear_z"
};

static double ndc_fwd(double z, double n, double f) { return f * (z - n) / ((f - n) * z); }
static double ndc_rev(double z, double n, double f) { return n * (f - z) / ((f - n) * z); }
static double ndc_log(double z, double n, double f) { return log(z / n) / log(f / n); }
static double ndc_lin(double z, double n, double f) { return (z - n) / (f - n); }

/* decreasing formats store depth in reverse order */
static int is_decreasing(DepthFmt k) { return k == FMT_FLOAT_REV || k == FMT_UNORM_REV; }

/* stored coordinate w(z) of format k */
static double stored(DepthFmt k, double z, double n, double f) {
    switch (k) {
    case FMT_UNORM:
    case FMT_FLOAT_FWD: return ndc_fwd(z, n, f);
    case FMT_UNORM_REV:
    case FMT_FLOAT_REV: return ndc_rev(z, n, f);
    case FMT_LOG:       return ndc_log(z, n, f);
    default:            return ndc_lin(z, n, f);
    }
}

/* |dw/dz| for the stored coordinate */
static double stored_deriv(DepthFmt k, double z, double n, double f) {
    switch (k) {
    case FMT_UNORM:
    case FMT_UNORM_REV:
    case FMT_FLOAT_FWD:
    case FMT_FLOAT_REV: return f * n / ((f - n) * z * z);
    case FMT_LOG:       return 1.0 / (z * log(f / n));
    default:            return 1.0 / (f - n);
    }
}

static double code_count(int b) { return ldexp(1.0, b) - 1.0; }

/* spacing of b-bit codes in the stored coordinate at stored value v.
   float spacing is relative: ulp = 2^(floor(log2 v) - (b-1)) for b significand bits. */
static double quantum(DepthFmt k, double v, int b) {
    if (k == FMT_UNORM || k == FMT_UNORM_REV || k == FMT_LOG || k == FMT_LINEAR_Z)
        return 1.0 / code_count(b);
    if (!(v > 0.0)) return 0.0;
    return ldexp(1.0, ilogb(v) - (b - 1));
}

/* absolute depth step of format k at distance z (the quantity C1 exposes) */
static double step_dz(DepthFmt k, double z, double n, double f, int b) {
    double q = quantum(k, stored(k, z, n, f), b);
    return q / stored_deriv(k, z, n, f);
}

/* uniform-in-z step using all codes: the absolute-metric optimum */
static double ideal_abs_dz(double n, double f, int b) { return (f - n) / code_count(b); }
/* optimal constant *relative* error with B codes over r octaves: a grid uniform
   in log z has step ln(r)/B, and no constant-relative grid can beat it */
static double ideal_rel(double n, double f, int b) { return log(f / n) / code_count(b); }

/* worst absolute step, or worst relative step, over z in [n,f] */
static double worst_step(DepthFmt k, double n, double f, int b, int rel) {
    const int N = 8192;
    double worst = 0.0, r = f / n;
    for (int i = 0; i <= N; i++) {
        double z = n * pow(r, (double)i / N);
        double d = step_dz(k, z, n, f, b);
        if (rel) d /= z;
        if (d > worst) worst = d;
    }
    return worst;
}

/* (M): does the format keep its depth step under eps on all of [n,f]? */
static int meets_eps(DepthFmt k, double n, double f, int b, double eps, int rel) {
    const int N = 8192;
    double r = f / n;
    for (int i = 0; i <= N; i++) {
        double z = n * pow(r, (double)i / N);
        double d = step_dz(k, z, n, f, b);
        if (rel) d /= z;
        if (d > eps) return 0;
    }
    return 1;
}

/* bits each format needs to reach relative precision rel = 2^-k with r = f/n */
static double bits_unorm_rel(double r, double rel) { return log2(r - 1.0) + log2(1.0 / rel); }
static double bits_log_rel(double r, double rel)   { return log2(log(r)) + log2(1.0 / rel); }
static double bits_rev_rel(double rel)             { return log2(1.0 / rel); }

/* first z where the format's step exceeds a separation (depth resolvability) */
static double resolve_limit(DepthFmt k, double n, double f, int b, double sep) {
    const int N = 8192;
    double r = f / n;
    for (int i = 0; i <= N; i++) {
        double z = n * pow(r, (double)i / N);
        if (step_dz(k, z, n, f, b) > sep) return z;
    }
    return f;
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

int main(void) {
    const double n = 0.1, f = 1000.0, r = f / n;
    const int b = 24;
    const double abs_opt = ideal_abs_dz(n, f, b);
    const double rel_opt = ideal_rel(n, f, b);

    printf("n=%g f=%g r=%g b=%d  abs_opt=%.3e  rel_opt=%.3e\n", n, f, r, b, abs_opt, rel_opt);
    printf("%-10s %12s %12s %12s %12s\n",
           "format", "dz(near)", "dz(far)", "abs/opt", "rel/opt");
    for (int k = 0; k < FMT_COUNT; k++)
        printf("%-10s %12.3e %12.3e %12.4g %12.4g\n", fmt_name[k],
               step_dz((DepthFmt)k, n, n, f, b),
               step_dz((DepthFmt)k, f, n, f, b),
               worst_step((DepthFmt)k, n, f, b, 0) / abs_opt,
               worst_step((DepthFmt)k, n, f, b, 1) / rel_opt);

    /* J converts a stored step into a depth step; check against a numerical
       derivative of the projection */
    {
        double z = 37.0, h = 1e-6;
        double jn = (ndc_fwd(z + h, n, f) - ndc_fwd(z - h, n, f)) / (2 * h);
        double j = f * n / ((f - n) * z * z);
        check("jacobian_matches", fabs(jn - j) / j < 1e-6);
    }

    /* C1: every candidate is monotone, so monotonicity alone chooses nothing */
    {
        int mono = 1;
        for (int k = 0; k < FMT_COUNT; k++) {
            double prev = stored((DepthFmt)k, n, n, f);
            double sign = is_decreasing((DepthFmt)k) ? -1.0 : 1.0;
            for (int i = 1; i <= 256; i++) {
                double z = n * pow(r, i / 256.0);
                double cur = stored((DepthFmt)k, z, n, f);
                if ((cur - prev) * sign <= 0.0) mono = 0;
                prev = cur;
            }
        }
        check("all_formats_monotone", mono);
    }

    /* monotone encoder maps min depth to an extremum of its codes; which
       extremum flips with direction, but min-in-code == min-in-depth */
    {
        double zs[4] = { 12.0, 3.0, 40.0, 7.0 };
        double zmin = zs[0];
        for (int i = 1; i < 4; i++) if (zs[i] < zmin) zmin = zs[i];
        int exact = 1;
        for (int k = 0; k < FMT_COUNT; k++) {
            int dec = is_decreasing((DepthFmt)k);
            double m = stored((DepthFmt)k, zs[0], n, f);
            for (int i = 1; i < 4; i++) {
                double v = stored((DepthFmt)k, zs[i], n, f);
                if (dec ? v > m : v < m) m = v;
            }
            if (fabs(m - stored((DepthFmt)k, zmin, n, f)) > 1e-12) exact = 0;
        }
        check("hzb_min_format_agnostic", exact);
    }

    /* unorm: uniform in s = uniform in 1/z, so it inherits z^2. r times too
       coarse at f and r times too fine at n; worst loss = r on BOTH metrics */
    {
        double ratio_far = step_dz(FMT_UNORM, f, n, f, b) / abs_opt;
        double ratio_near = abs_opt / step_dz(FMT_UNORM, n, n, f, b);
        check("unorm_far_loss_is_r", fabs(ratio_far - r) / r < 2e-3);
        check("unorm_near_gain_is_1_over_r", fabs(ratio_near - r) / r < 2e-3);
        check("unorm_abs_loss_is_r",
              fabs(worst_step(FMT_UNORM, n, f, b, 0) / abs_opt - r) / r < 2e-3);
        check("unorm_rel_loss_is_r_over_ln_r",
              fabs(worst_step(FMT_UNORM, n, f, b, 1) / rel_opt - r / log(r)) / (r / log(r)) < 2e-3);
    }

    /* reversal without float is a no-op: uniform-u has exactly unorm's step */
    {
        int same = 1;
        for (int i = 0; i <= 512; i++) {
            double z = n * pow(r, i / 512.0);
            double a = step_dz(FMT_UNORM, z, n, f, b);
            double c = step_dz(FMT_UNORM_REV, z, n, f, b);
            if (fabs(a - c) / a > 1e-12) same = 0;
        }
        check("unorm_rev_equals_unorm", same);
    }

    /* forward float tracks unorm inside the top binade, then loses one more
       bit at s == 1; worst is 2r on both metrics */
    {
        double zf = 0.999 * f;
        check("float_fwd_matches_unorm_interior",
              fabs(step_dz(FMT_FLOAT_FWD, zf, n, f, b) / step_dz(FMT_UNORM, zf, n, f, b) - 1.0) < 1e-3);
        check("float_fwd_abs_loss_is_2r",
              fabs(worst_step(FMT_FLOAT_FWD, n, f, b, 0) / abs_opt - 2.0 * r) / (2.0 * r) < 2e-3);
        check("float_fwd_rel_loss_is_2r_over_ln_r",
              fabs(worst_step(FMT_FLOAT_FWD, n, f, b, 1) / rel_opt - 2.0 * r / log(r)) / (2.0 * r / log(r)) < 2e-3);
    }

    /* log: exactly uniform relative; ln r too coarse on the absolute metric */

    /* log: exactly uniform relative (ratio 1); ln r too coarse on absolute */
    check("log_abs_loss_is_ln_r",
          fabs(worst_step(FMT_LOG, n, f, b, 0) / abs_opt - log(r)) / log(r) < 2e-3);
    check("log_rel_loss_is_one",
          fabs(worst_step(FMT_LOG, n, f, b, 1) / rel_opt - 1.0) < 1e-12);

    /* linear-z: exactly uniform absolute; relative loss r/ln r near n */
    check("linear_abs_loss_is_one",
          fabs(worst_step(FMT_LINEAR_Z, n, f, b, 0) / abs_opt - 1.0) < 1e-12);
    check("linear_rel_loss_is_r_over_ln_r",
          fabs(worst_step(FMT_LINEAR_Z, n, f, b, 1) / rel_opt - r / log(r)) / (r / log(r)) < 2e-3);

    /* reverse float: the one format within 2x of the ABSOLUTE optimum, and its
       relative error is independent of r. (revz/rel_opt < 1 below is a ratio at
       equal significand/code count; float also spends sign+exponent bits, so
       do not read it as a bit-budget win over log -- log is the exact
       relative-metric optimum.) */
    {
        double a = worst_step(FMT_FLOAT_REV, n, f, b, 0) / abs_opt;
        double rl = worst_step(FMT_FLOAT_REV, n, f, b, 1) / rel_opt;
        check("revz_abs_within_half", a > 0.3 && a < 0.6);
        check("revz_rel_ratio_under_half_codecount", rl > 0.0 && rl < 0.5);
        check("revz_rel_at_most_2_minus_b_plus_1",
              worst_step(FMT_FLOAT_REV, n, f, b, 1) <= ldexp(1.0, 1 - b) * 1.01);
        check("revz_rel_worse_than_plain_2_minus_b",
              worst_step(FMT_FLOAT_REV, n, f, b, 1) > ldexp(1.0, -b));
    }
    {
        double r2 = 1e6, f2 = 1.0 * r2;
        check("revz_abs_bound_independent_of_r",
              worst_step(FMT_FLOAT_REV, 1.0, f2, b, 0) / ideal_abs_dz(1.0, f2, b) < 0.6);
        check("revz_rel_bound_independent_of_r",
              worst_step(FMT_FLOAT_REV, 1.0, f2, b, 1) <= ldexp(1.0, 1 - b) * 1.01);
    }

    /* (M) evaluated under each metric, b=16, r=1e4:
       absolute eps=1.5*opt : linear and rev pass, unorm and log fail
       relative eps=2^-12  : log and rev pass, unorm and linear fail */
    {
        int b16 = 16;
        double eps_a = 1.5 * ideal_abs_dz(n, f, b16);
        check("M_abs_linear", meets_eps(FMT_LINEAR_Z, n, f, b16, eps_a, 0));
        check("M_abs_revz", meets_eps(FMT_FLOAT_REV, n, f, b16, eps_a, 0));
        check("M_abs_reject_unorm", !meets_eps(FMT_UNORM, n, f, b16, eps_a, 0));
        check("M_abs_reject_log", !meets_eps(FMT_LOG, n, f, b16, eps_a, 0));

        double eps_r = ldexp(1.0, -12);
        check("M_rel_log", meets_eps(FMT_LOG, n, f, b16, eps_r, 1));
        check("M_rel_revz", meets_eps(FMT_FLOAT_REV, n, f, b16, eps_r, 1));
        check("M_rel_reject_unorm", !meets_eps(FMT_UNORM, n, f, b16, eps_r, 1));
        check("M_rel_reject_linear", !meets_eps(FMT_LINEAR_Z, n, f, b16, eps_r, 1));
    }

    /* bit budget for relative eps=2^-16: unorm needs log2(r-1) extra bits,
       log needs log2(ln r), reverse float needs none */
    {
        double rel = ldexp(1.0, -16);
        double bu = bits_unorm_rel(r, rel), br = bits_rev_rel(rel), bl = bits_log_rel(r, rel);
        check("bits_unorm_plus_log2r", bu > 29.0 && bu < 29.5);
        check("bits_revz_is_k", fabs(br - 16.0) < 1e-9);
        check("bits_log_plus_log2lnr", bl > 19.0 && bl < 19.5);
        int bneed = (int)ceil(bu);
        check("unorm_budget_sufficient",
              step_dz(FMT_UNORM, f * 0.999, n, f, bneed) / (f * 0.999) <= rel * 1.01);
        check("unorm_24bit_misses_2_minus_16", !meets_eps(FMT_UNORM, n, f, b, rel, 1));
        check("revz_24bit_meets_2_minus_16", meets_eps(FMT_FLOAT_REV, n, f, b, rel, 1));
    }

    /* the motivating far-field case: at z=0.9f a 1-unit gap collapses under
       16-bit unorm (step ~123) and is resolved by every other format */
    {
        double z0 = 0.9 * f, gap = 1.0;
        check("far_gap_collapses_unorm16", step_dz(FMT_UNORM, z0, n, f, 16) > gap);
        check("far_gap_collapses_unormrev16", step_dz(FMT_UNORM_REV, z0, n, f, 16) > gap);
        check("far_gap_resolves_revz16", step_dz(FMT_FLOAT_REV, z0, n, f, 16) < gap);
        check("far_gap_resolves_log16", step_dz(FMT_LOG, z0, n, f, 16) < gap);
        check("far_gap_resolves_linear16", step_dz(FMT_LINEAR_Z, z0, n, f, 16) < gap);
        printf("resolve_limit(sep=1) unorm16=%.1f revz16=%.1f log16=%.1f linear16=%.1f  (f=%.0f)\n",
               resolve_limit(FMT_UNORM, n, f, 16, 1.0), resolve_limit(FMT_FLOAT_REV, n, f, 16, 1.0),
               resolve_limit(FMT_LOG, n, f, 16, 1.0), resolve_limit(FMT_LINEAR_Z, n, f, 16, 1.0), f);
    }

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
