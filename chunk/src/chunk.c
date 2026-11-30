
/* chunk: pick terrain chunk size by minimizing draw + seam cost, slope-capped. */
#include <stdio.h>
#include <math.h>

/* Cost model for drawing terrain as a grid of square chunks.

   D(s)   = chunks covering the view (whole chunks; boundary ones count once)
          = F/s^2 + P/(2s)          F = frustum footprint area, P = its perimeter
   C_chunk(s) = d + k*s^2           d = per-chunk overhead, k = geometry per m^2
   C_seam(s)  = e * (2F/s + P)      seam length inside the drawn patch
   C(s) = D(s)*C_chunk(s) + C_seam(s)

   The P/(2s) boundary term times k*s^2 gives a kP/2*s term that grows with s;
   that is what balances the per-chunk and seam terms.  Without it the cost is
   monotone decreasing in s (one giant chunk always wins), so an interior
   optimum only exists when boundary chunks and per-area cost are modelled. */
typedef struct {
    double area;          /* A: terrain area, m^2 */
    double frustum_area;  /* F: frustum footprint on the ground, m^2 */
    double frustum_perim; /* P: perimeter of that footprint, m */
    double per_chunk;     /* d: draw/rebase/LOD-select cost per chunk */
    double per_area;      /* k: geometry cost per m^2 drawn */
    double per_seam_m;    /* e: seam cost per metre */
} ChunkModel;

static double covered_chunks(double s, const ChunkModel* m) {
    return m->frustum_area / (s * s) + m->frustum_perim / (2.0 * s);
}

static double total_cost(double s, const ChunkModel* m) {
    double per = m->per_chunk + m->per_area * s * s;
    double seam_len = 2.0 * m->frustum_area / s + m->frustum_perim;
    return covered_chunks(s, m) * per + m->per_seam_m * seam_len;
}

/* C'(s) = kP/2 - 2Fd/s^3 - (Pd/2 + 2Fe)/s^2, strictly increasing for s > 0 */
static double total_cost_deriv(double s, const ChunkModel* m) {
    double k = m->per_area, P = m->frustum_perim, F = m->frustum_area;
    double d = m->per_chunk, e = m->per_seam_m;
    return 0.5 * k * P - 2.0 * F * d / (s * s * s) - (0.5 * P * d + 2.0 * F * e) / (s * s);
}

/* chunk side that minimizes the cost; -2 if P=0 leaves no interior minimum */
static int chunk_optimum(const ChunkModel* m, double* s_out) {
    if (!m || !s_out) return -1;
    if (m->area <= 0.0 || m->frustum_area <= 0.0 || m->frustum_perim <= 0.0 ||
        m->per_chunk <= 0.0 || m->per_area <= 0.0 || m->per_seam_m < 0.0) return -1;
    double lo = 1e-3, hi = 1.0;
    while (total_cost_deriv(hi, m) < 0.0) {
        hi *= 2.0;
        if (hi > 1e15) return -3;
    }
    for (int i = 0; i < 200; i++) {
        double mid = 0.5 * (lo + hi);
        if (total_cost_deriv(mid, m) < 0.0) lo = mid; else hi = mid;
    }
    *s_out = 0.5 * (lo + hi);
    return 0;
}

/* steep ground shows cracks sooner: a chunk may rise at most height_budget
   over its own side, so s <= height_budget / tan(slope) */
static double slope_chunk_limit(double slope_rad, double height_budget) {
    if (height_budget <= 0.0 || slope_rad < 0.0 || slope_rad >= 1.5707963) return -1.0;
    double t = tan(slope_rad);
    if (t <= 1e-9) return INFINITY;
    return height_budget / t;
}

typedef struct {
    int n_side;          /* chunks per side */
    double chunk_size;   /* actual side after grid rounding, m */
    double chunk_count;  /* n_side^2 */
    double covered;      /* chunks the frustum covers */
    double cost;
    int slope_bound;     /* 1 if the slope cap set the size */
} ChunkPlan;

/* round the continuous optimum to a square grid; slope cap is a hard limit so
   round the count up when it binds, otherwise round down to stay under the cap */
static int chunk_plan(const ChunkModel* m, double slope_rad, double height_budget,
                      ChunkPlan* out) {
    if (!out) return -1;
    double s_cost = 0.0;
    int rc = chunk_optimum(m, &s_cost);
    if (rc != 0) return rc;
    double s_slope = slope_chunk_limit(slope_rad, height_budget);
    if (s_slope < 0.0) return -2;
    int bounded = (s_slope < s_cost);
    double s_cap = bounded ? s_slope : s_cost;
    double n = m->area / (s_cap * s_cap);
    double root = sqrt(n);
    int k = bounded ? (int)ceil(root - 1e-9) : (int)floor(root + 1e-9);
    if (k < 1) k = 1;
    out->n_side = k;
    out->chunk_count = (double)k * (double)k;
    out->chunk_size = sqrt(m->area) / (double)k;
    out->covered = covered_chunks(out->chunk_size, m);
    out->cost = total_cost(out->chunk_size, m);
    out->slope_bound = bounded;
    return 0;
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

static double rel_err(double a, double b) { return fabs(a - b) / fabs(b); }

int main(void) {
    /* 4 km x 4 km terrain; 500 m view, 60 deg horizontal FOV;
       cost units: one chunk draw = 1, geometry 1e-3 per m^2, seam 1e-2 per m */
    ChunkModel m = { 16.0e6, 1.44e5, 2000.0, 1.0, 1.0e-3, 1.0e-2 };

    double s_opt = 0.0;
    check("opt_ok", chunk_optimum(&m, &s_opt) == 0);
    double n_opt = m.area / (s_opt * s_opt);
    printf("s_opt=%.4f n_opt=%.1f cost=%.4f\n", s_opt, n_opt, total_cost(s_opt, &m));

    check("opt_stationary", fabs(total_cost_deriv(s_opt, &m)) < 1e-6);
    check("opt_interior", total_cost(s_opt, &m) < total_cost(0.8 * s_opt, &m));
    check("opt_interior_hi", total_cost(s_opt, &m) < total_cost(1.2 * s_opt, &m));
    check("count_consistent", rel_err(n_opt * s_opt * s_opt, m.area) < 1e-12);
    check("deriv_rising", total_cost_deriv(0.5 * s_opt, &m) < total_cost_deriv(1.5 * s_opt, &m));

    ChunkPlan flat;
    check("flat_plan", chunk_plan(&m, 0.0, 40.0, &flat) == 0);
    check("flat_cost_bound", flat.slope_bound == 0);
    check("flat_count_under_cap", flat.chunk_count <= n_opt + 1e-9);
    check("flat_size_within_20pct", rel_err(flat.chunk_size, s_opt) < 0.2);
    check("flat_count_within_20pct", rel_err(flat.chunk_count, n_opt) < 0.2);
    check("flat_pair_consistent", rel_err(flat.chunk_count * flat.chunk_size * flat.chunk_size, m.area) < 1e-12);
    printf("flat: %dx%d s=%.3f n=%.0f covered=%.2f cost=%.3f\n",
           flat.n_side, flat.n_side, flat.chunk_size, flat.chunk_count, flat.covered, flat.cost);

    double s30 = slope_chunk_limit(30.0 * 3.14159265 / 180.0, 40.0);
    double s45 = slope_chunk_limit(45.0 * 3.14159265 / 180.0, 40.0);
    double s60 = slope_chunk_limit(60.0 * 3.14159265 / 180.0, 40.0);
    check("flat_unbounded", isinf(slope_chunk_limit(0.0, 40.0)));
    check("slope_monotone", s60 < s45 && s45 < s30);

    ChunkPlan p30, p45, p60;
    check("plan30", chunk_plan(&m, 30.0 * 3.14159265 / 180.0, 40.0, &p30) == 0);
    check("plan45", chunk_plan(&m, 45.0 * 3.14159265 / 180.0, 40.0, &p45) == 0);
    check("plan60", chunk_plan(&m, 60.0 * 3.14159265 / 180.0, 40.0, &p60) == 0);
    check("slope_binds_30", p30.slope_bound == 1 && p30.chunk_size <= s30 + 1e-9);
    check("slope_binds_45", p45.slope_bound == 1 && p45.chunk_size <= s45 + 1e-9);
    check("slope_binds_60", p60.slope_bound == 1 && p60.chunk_size <= s60 + 1e-9);
    check("slope_size_within_20pct", rel_err(p45.chunk_size, s45) < 0.2);
    check("slope_pair_consistent",
          rel_err(p45.chunk_count * p45.chunk_size * p45.chunk_size, m.area) < 1e-12);
    printf("30deg: %dx%d s=%.3f n=%.0f\n", p30.n_side, p30.n_side, p30.chunk_size, p30.chunk_count);
    printf("45deg: %dx%d s=%.3f n=%.0f\n", p45.n_side, p45.n_side, p45.chunk_size, p45.chunk_count);
    printf("60deg: %dx%d s=%.3f n=%.0f\n", p60.n_side, p60.n_side, p60.chunk_size, p60.chunk_count);

    ChunkModel bad = m;
    bad.frustum_area = 0.0;
    check("bad_model", chunk_optimum(&bad, &s_opt) == -1);
    ChunkModel nop = m;
    nop.frustum_perim = 0.0;
    check("no_boundary_no_min", chunk_optimum(&nop, &s_opt) == -1);
    check("bad_plan", chunk_plan(NULL, 0.0, 40.0, &flat) == -1);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
