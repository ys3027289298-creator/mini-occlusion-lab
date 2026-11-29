
/* test.c: self-check for the three-segment map and the two-feature measure.
 *
 * Run with `make test`. It prints one line per invariant and a final
 * all_ok flag, matching the other modules in this repo. */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "adaptive.h"

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) {
        failures++;
        fprintf(stderr, "  FAILED: %s\n", name);
    }
}

static int near(float a, float b, float eps) { return fabsf(a - b) <= eps; }

int main(void) {
    CullPolicy c, p;

    /* --- feature maps: monotone, clamped --- */
    check("ephi_low_clamped",  near(ad_e_phi(0.01f), 0.0f, 1e-6f));
    check("ephi_high_clamped", near(ad_e_phi(0.50f), 1.0f, 1e-6f));
    check("ephi_increases",    ad_e_phi(0.10f) > ad_e_phi(0.08f));
    check("em_low_clamped",    near(ad_e_m(0.005f), 1.0f, 1e-6f));
    check("em_high_clamped",   near(ad_e_m(0.9f), 0.0f, 1e-6f));
    /* m runs the other way: more motion -> lower e_m */
    check("em_decreases_with_motion", ad_e_m(0.2f) < ad_e_m(0.1f));

    /* --- s: product, so either feature alone can pin it low --- */
    check("s_zero_when_no_occluders", ad_aggression(&(SceneFeatures){0.01f, 0.005f}) == 0.0f);
    check("s_zero_when_fast",         ad_aggression(&(SceneFeatures){0.30f, 0.9f}) == 0.0f);
    check("s_high_when_both",         ad_aggression(&(SceneFeatures){0.50f, 0.005f}) > 0.99f);

    /* --- the three-segment map: endpoints and continuity --- */
    cull_policy(&(SceneFeatures){0.001f, 0.9f}, &c);    /* conservative end */
    check("cons_s_low",   c.s == 0.0f);
    check("cons_margin",  near(c.margin, 2.0f, 1e-5f));
    check("cons_level",   c.level == 3);
    check("cons_no_occ",  c.occlusion == 0);

    cull_policy(&(SceneFeatures){0.50f, 0.005f}, &p);     /* aggressive end */
    check("aggr_s_high",  p.s > 0.99f);
    check("aggr_margin",  near(p.margin, A_MARGIN_MIN + 1e-6f, 2e-3f) || p.margin < 0.16f);
    check("aggr_level",   p.level == 0);
    check("aggr_occ",     p.occlusion == 1);

    /* margin continuous at both breakpoints: the two adjacent segments must
     * agree at the joint s, awkward to hit exactly through the product, so
     * check the branch expressions against the left/right limits. */
    check("margin_join_low",  near(2.0f - 4.0f * A_S_OCC, 1.3f - 1.2f * A_S_OCC, 1e-6f));
    check("margin_join_high", near(1.3f - 1.2f * A_S_FULL, 1.15f - 1.0f * A_S_FULL, 1e-6f));
    /* and actually evaluate just around the first joint through cull_policy */
    SceneFeatures fa = { A_PHI_0 + (A_S_OCC - 0.002f) * (A_PHI_1 - A_PHI_0), 0.0f };
    SceneFeatures fb = { A_PHI_0 + (A_S_OCC + 0.002f) * (A_PHI_1 - A_PHI_0), 0.0f };
    CullPolicy qa, qb;
    cull_policy(&fa, &qa); cull_policy(&fb, &qb);
    check("margin_continuous_at_joint", near(qa.margin, qb.margin, 0.02f));

    /* monotonicity of every output over a sweep of s */
    float prev_margin = 1e9f;
    int prev_level = 9, monotone = 1, occ_seen = 0, occ_never_back = 1;
    for (int i = 0; i <= 100; i++) {
        float s = i / 100.0f;
        /* invert the product with e_m = 1 so s is directly set by phi */
        SceneFeatures f = { A_PHI_0 + s * (A_PHI_1 - A_PHI_0), A_M_1 * 0.25f };
        CullPolicy q;
        cull_policy(&f, &q);
        if (q.margin > prev_margin + 1e-6f) monotone = 0;
        if (q.level > prev_level) monotone = 0;
        prev_margin = q.margin; prev_level = q.level;
        if (q.occlusion && !occ_seen) occ_seen = 1;
        if (!q.occlusion && occ_seen) occ_never_back = 0;
    }
    check("outputs_monotone_in_s", monotone);
    check("occlusion_switches_once", occ_never_back);
    check("occlusion_engaged", occ_seen);

    /* --- measure: a plain builds phi low and m high; a corridor the reverse */
    static FrameStats plain;
    memset(&plain, 0, sizeof(plain));
    plain.screen_w = 1920; plain.screen_h = 1080;
    plain.fov_y_rad = 1.0f;
    plain.occluder_area = 0.02f * 1920.0f * 1080.0f;
    plain.n_obj = 2;
    plain.obj_valid[0] = 1; plain.obj_valid[1] = 1;
    plain.obj_z[0] = 40.0f; plain.obj_z_prev[0] = 40.9f;   /* 0.9 m/frame */
    plain.obj_z[1] = 55.0f; plain.obj_z_prev[1] = 55.9f;
    SceneFeatures fp;
    check("measure_plain_ok", cull_measure(&plain, &fp) == 0);
    check("measure_plain_phi", near(fp.phi, 0.02f, 1e-4f));
    check("measure_plain_m_high", fp.m > A_M_0);

    FrameStats corr;
    memset(&corr, 0, sizeof(corr));
    corr.screen_w = 1920; corr.screen_h = 1080;
    corr.fov_y_rad = 1.0f;
    corr.occluder_area = 0.22f * 1920.0f * 1080.0f;
    corr.n_obj = 1;
    corr.obj_valid[0] = 1;
    corr.obj_z[0] = 6.0f; corr.obj_z_prev[0] = 6.08f;      /* 0.08 m/frame */
    corr.obj_x[0] = 0.5f; corr.obj_x_prev[0] = 0.53f;
    SceneFeatures fc;
    check("measure_corr_ok", cull_measure(&corr, &fc) == 0);
    check("measure_corr_phi_high", fc.phi > 0.2f);
    check("measure_corr_m_low", fc.m < A_M_0);

    check("measure_bad_frame", cull_measure(NULL, &fc) == -1);
    check("measure_bad_dims",  cull_measure(&(FrameStats){0}, &fc) < 0);

    /* --- depth test moves the right way: aggressive culls more --- */
    CullPolicy cons, aggr;
    cull_policy(&(SceneFeatures){0.001f, 0.9f}, &cons);
    cull_policy(&(SceneFeatures){0.50f, 0.005f}, &aggr);
    /* box at 10.3 is clearly behind 9.95 by more than the aggressive margin */
    check("cons_keeps_box",  !cull_is_occluded(&cons, 9.95f, 10.3f, 100.0f));
    check("aggr_culls_box",   cull_is_occluded(&aggr, 9.95f, 10.3f, 100.0f));
    check("distance_cut_wins", !cull_should_query(&aggr, 150.0f, 100.0f));

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
