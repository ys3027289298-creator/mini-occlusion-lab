
/* cullcost driver: structural sweeps, calibrated timing, the two endpoints.
   build: make ; run: make test
   strength axis convention used in every table:
     strength 0 = coarsest level (few culls, cheap queries) -> increasing
     strength k = pyramid level (MAX_LEVELS-1-k) (more culls, 4x texels/step). */
#include "core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

double override_or_measured(const char* name, double measured);

static int strength_of_level(int L) { return MAX_LEVELS - 1 - L; }
static int level_of_strength(int k) { return MAX_LEVELS - 1 - k; }

int main(int argc, char** argv) {
    static Obj objs[N_OBJ], work[N_OBJ];
    static float depth[SIDE * SIDE];
    static float levels[2 * SIDE * SIDE];
    int offsets[MAX_LEVELS];

    unsigned seed = 20261130u;
    if (argc > 1) seed = (unsigned)strtoul(argv[1], NULL, 10);
    scene_build(objs, depth, seed);
    int nlev = hzb_build_max(depth, levels, offsets);
    if (nlev != MAX_LEVELS) {
        printf("hzb_levels_bad=%d\n", nlev);
        return 1;
    }

    static LevelStat real[MAX_LEVELS], locked[MAX_LEVELS];
    sweep_realistic(objs, levels, offsets, real, work);
    sweep_mergelocked(objs, levels, offsets, locked);

    /* --- calibrate unit costs (env overridable) -------------------------- */
    double q_ns   = override_or_measured("CULLCOST_Q_NS",  bench_query_per_texel_ns());
    double dc_ns  = override_or_measured("CULLCOST_DC_NS", bench_dc_per_call_ns());
    double tri_ns = override_or_measured("CULLCOST_TRI_NS", bench_tri_per_tri_ns());
    int tris = LEVEL0_TRI;
    const char* tenv = getenv(TRI_ENV);
    if (tenv && *tenv) { int v = atoi(tenv); if (v > 0) tris = v; }
    double c_obj_ns = tri_ns * tris;                      /* one object's triangles */

    printf("== calibration (ns per unit; env-overridable) ==\n");
    printf("query_per_texel_ns=%.4f\n", q_ns);
    printf("drawcall_ns=%.4f\n", dc_ns);
    printf("triangle_ns=%.6f  tris_per_object=%d  object_tri_ns=%.2f\n",
           tri_ns, tris, c_obj_ns);
    printf("rho_dc=dc/q=%.1f  rho_tri=object/q=%.1f\n",
           dc_ns / q_ns, c_obj_ns / q_ns);

    /* --- structural invariants, independent of any timing ---------------
       level indices run fine (0) -> coarse (8):
       1. cull sets nested: a finer level culls every object the coarser did
       2. query work grows when refining (finer level reads more rect texels)  */
    int nested = 1, tex_grow = 1;
    for (int L = 1; L < MAX_LEVELS; L++) {
        if (real[L - 1].culled < real[L].culled) nested = 0;
        if (real[L - 1].texels <= real[L].texels) tex_grow = 0;
    }
    printf("check_cull_nested=%d check_texel_grows=%d\n", nested, tex_grow);

    /* --- per-level tables, coarse (weak cull) -> fine (strong cull) ------
       dT  = total cost vs no-cull submission baseline (q + dc - savings)
       dm  = marginal cost of taking this step from the previous strength     */
    double dT_real[MAX_LEVELS], dm_lock[MAX_LEVELS];
    printf("\n== realistic path: batch breakup allowed ==\n");
    printf(" k  L  cull%%   broken dc_delta groups  tex/obj   "
           "q_us  dc_us  save_us   dT_us\n");
    for (int k = 0; k < MAX_LEVELS; k++) {
        int L = level_of_strength(k);
        const LevelStat* s = &real[L];
        double qus  = s->texels * q_ns / 1e3;
        double dcus = s->dc_delta * dc_ns / 1e3;
        double sav  = (double)s->culled * c_obj_ns / 1e3;
        double dT   = qus + dcus - sav;           /* switch saving = 0 */
        dT_real[L] = dT;
        printf("%2d %2d %6.2f %7d %9d %6d %8.1f %7.2f %7.2f %8.2f %8.2f\n",
               k, L, 100.0 * s->culled / N_OBJ, s->broken_batches,
               s->dc_delta, s->groups_surviving,
               (double)s->texels / N_OBJ, qus, dcus, sav, dT);
    }

    printf("\n== merge-locked path: breakup impossible (right-endpoint probe) ==\n");
    printf(" k  L  cull%%   dc_delta groups  tex/obj   "
           "q_us  dc_us  save_us   dT_us    dm_us   r_star\n");
    for (int k = 0; k < MAX_LEVELS; k++) {
        int L = level_of_strength(k);
        const LevelStat* s = &locked[L];
        double qus  = s->texels * q_ns / 1e3;
        double dcus = s->dc_delta * dc_ns / 1e3;
        double sav  = (double)s->culled * c_obj_ns / 1e3;
        double dT   = qus + dcus - sav;
        double dm;
        if (k == 0) {
            dm = dT;                                  /* step from no-cull */
        } else {
            const LevelStat* p = &locked[level_of_strength(k - 1)];
            dm = ((double)(s->texels - p->texels) * q_ns
                  + (double)(s->dc_delta - p->dc_delta) * dc_ns
                  - (double)(s->culled - p->culled) * c_obj_ns) / 1e3;
        }
        dm_lock[L] = dm;
        /* machine-independent breakeven marker for mechanism 3 alone:
           rho_tri* = extra texels / extra culls.  When the measured
           object/query cost ratio falls below this, this refinement's query
           cost by itself exceeds its triangle savings -- the right endpoint. */
        double rstar = -1.0;
        if (k > 0) {
            const LevelStat* p = &locked[level_of_strength(k - 1)];
            long long dtex = s->texels - p->texels;
            int dkill = s->culled - p->culled;
            if (dkill > 0) rstar = (double)dtex / dkill;
        }
        printf("%2d %2d %6.2f %9d %6d %8.1f %7.2f %7.2f %8.2f %8.2f %8.2f %8.2f\n",
               k, L, 100.0 * s->culled / N_OBJ, s->dc_delta,
               s->groups_surviving, (double)s->texels / N_OBJ,
               qus, dcus, sav, dT, dm, rstar);
    }

    /* state-switch saving must be exactly zero until whole groups vanish:
       a group is still entered whenever one member survives. */
    int switches_zero = 1;
    for (int L = 0; L < MAX_LEVELS; L++)
        if (real[L].groups_surviving > 0 &&
            real[L].groups_surviving != N_GROUP) switches_zero = 0;
    printf("\ncheck_switch_saving_zero_until_group_gone=%d (groups at finest=%d/%d)\n",
           switches_zero, real[0].groups_surviving, N_GROUP);

    /* ---------------- left endpoint: structural inference --------------- */
    double left_frac = 0.0;
    int left_batch = -1;
    int L_left = infer_left_endpoint(work, real, &left_frac, &left_batch);
    if (L_left < 0) {
        printf("LEFT_ENDPOINT undefined: no object is cullable at any level\n");
        return 1;
    }

    /* per-batch breakup thresholds: coarsest level at which each batch splits,
       i.e. the largest member threshold inside the batch. */
    int thresh[N_BATCH];
    for (int b = 0; b < N_BATCH; b++) thresh[b] = -1;
    for (int i = 0; i < N_OBJ; i++) {
        int t = work[i].first_cull_level;
        int b = work[i].batch;
        if (t > thresh[b]) thresh[b] = t;
    }
    printf("\n== left endpoint: inferred from batch structure (no timing) ==\n");
    printf("batch threshold histogram (level at which each batch first breaks):\n");
    int cum = 0;
    for (int L = MAX_LEVELS - 1; L >= 0; L--) {
        int cnt = 0;
        for (int b = 0; b < N_BATCH; b++) if (thresh[b] == L) cnt++;
        if (cnt) {
            cum += cnt;
            printf("  level %d (strength %2d): %3d batches break, cumulative %3d / %d\n",
                   L, strength_of_level(L), cnt, cum, N_BATCH);
        }
    }
    printf("LEFT_ENDPOINT level=%d strength=%d cull_frac=%.4f first_batch=%d\n",
           L_left, strength_of_level(L_left), left_frac, left_batch);

    /* ---------------- right endpoint: direct measurement ----------------
       The first *refinement step* whose marginal cost is positive.  k=0 is
       excluded: its cost is the price of doing any culling at all, not of
       doing more of it, and the endpoint is defined by mechanism 3 (query
       growth), which only appears across steps on the merge-locked path.     */
    printf("\n== right endpoint: measured on merge-locked path ==\n");
    int L_right = -1;
    for (int k = 1; k < MAX_LEVELS; k++) {
        int L = level_of_strength(k);
        int Lp = level_of_strength(k - 1);
        if (locked[L].culled == locked[Lp].culled) continue; /* no extra culls */
        if (dm_lock[L] > 0.0) { L_right = L; break; }
    }
    if (L_right < 0) {
        double best = -1e30;
        for (int k = 1; k < MAX_LEVELS; k++) {
            int L = level_of_strength(k), Lp = level_of_strength(k - 1);
            if (locked[L].culled == locked[Lp].culled) continue;
            if (dm_lock[L] > best) best = dm_lock[L];
        }
        printf("RIGHT_ENDPOINT not crossed under current coefficients "
               "(least-negative marginal over culling steps = %.2f us)\n", best);
        printf("  -> re-run in the heavy-driver regime, e.g.:\n");
        printf("     CULLCOST_DC_NS=1000 CULLCOST_Q_NS=1 CULLCOST_TRIS_PER_OBJ=8 ./cullcost\n");
    } else {
        printf("RIGHT_ENDPOINT level=%d strength=%d cull_frac=%.4f marginal=%.3f us\n",
               L_right, strength_of_level(L_right),
               (double)locked[L_right].culled / N_OBJ, dm_lock[L_right]);
    }

    /* ---------------- net-loss interval between them ---------------------
       Strength runs L_left (weak) -> L_right (fine); levels are numbered the
       other way, so the level loop is [L_right .. L_left].                   */
    printf("\n== net-loss interval (realistic path, calibrated) ==\n");
    int Lr = (L_right < 0) ? 0 : L_right;
    double worst = 0.0; int L_worst = L_left;
    double sum = 0.0; int span = 0, loss_steps = 0;
    for (int L = Lr; L <= L_left; L++) {     /* fine -> coarse = right -> left */
        if (dT_real[L] > worst) { worst = dT_real[L]; L_worst = L; }
        sum += dT_real[L];
        span++;
        if (dT_real[L] > 0.0) loss_steps++;
    }
    double frame_base_us =
        (double)N_BATCH * dc_ns / 1e3 +
        (double)N_GROUP * (dc_ns * 4.0) / 1e3 +      /* state change ~4 calls */
        (double)N_OBJ * c_obj_ns / 1e3;
    printf("structural interval levels [%d..%d] = strengths [%d..%d], width %d steps\n",
           Lr, L_left, strength_of_level(L_left), strength_of_level(Lr), span);
    printf("steps with measured net loss = %d / %d\n", loss_steps, span);
    printf("worst dT in interval = %.2f us at level %d (strength %d)\n",
           worst, L_worst, strength_of_level(L_worst));
    printf("average dT in interval = %.2f us\n", sum / (span ? span : 1));
    printf("baseline_frame=%.1f us  worst_pct_of_frame=%.2f%%\n",
           frame_base_us, 100.0 * worst / frame_base_us);

    /* sensitivity: hold structure fixed, vary the cost ratios.  each row
       recomputes the merge-locked marginals to locate its own right endpoint,
       then the realistic worst loss across [right, left].                    */
    printf("\n== sensitivity to cost ratios (structure held constant) ==\n");
    printf("regime                      rho_dc  rho_tri  right_L  right_k  worst_dT/q_tex  netloss_steps\n");
    struct { const char* name; double rho_dc, rho_tri; } sc[] = {
        { "active_coeffs", dc_ns / q_ns,            c_obj_ns / q_ns },
        { "typical_gpu",   100.0,                   300.0          },
        { "heavy_driver",  400.0,                   120.0          },
    };
    for (int j = 0; j < 3; j++) {
        int rL = -1;
        for (int k = 1; k < MAX_LEVELS; k++) {
            int L = level_of_strength(k);
            int Lp = level_of_strength(k - 1);
            if (locked[L].culled == locked[Lp].culled) continue;
            const LevelStat* s = &locked[L];
            const LevelStat* p = &locked[Lp];
            double dm = (double)(s->texels - p->texels)
                     + sc[j].rho_dc * (s->dc_delta - p->dc_delta)
                     - sc[j].rho_tri * (s->culled - p->culled);
            if (dm > 0.0) { rL = L; break; }
        }
        int floor_L = (rL < 0) ? 0 : rL;
        double w = 0.0; int losses = 0;
        for (int L = floor_L; L <= L_left; L++) {
            const LevelStat* s = &real[L];
            double dT = (double)s->texels + sc[j].rho_dc * s->dc_delta
                        - sc[j].rho_tri * s->culled;
            if (dT > w) w = dT;
            if (dT > 0.0) losses++;
        }
        if (rL < 0) {
            printf("%-24s %7.1f %8.1f %8s %8s %15.1f %14d\n",
                   sc[j].name, sc[j].rho_dc, sc[j].rho_tri,
                   "none", "none", w, losses);
        } else {
            printf("%-24s %7.1f %8.1f %8d %8d %15.1f %14d\n",
                   sc[j].name, sc[j].rho_dc, sc[j].rho_tri,
                   rL, strength_of_level(rL), w, losses);
        }
    }

    printf("\nall_ok=%d\n", nested && tex_grow);
    return (nested && tex_grow) ? 0 : 1;
}
