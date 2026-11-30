
/* order_sim: cull-first vs LOD-first, driven by scripted per-frame traces.
   No renderer: visibility and projected size are inputs, so the hysteresis
   state machine is exercised deterministically and rates are reproducible.

   Mechanism under test:
     cull-first runs the LOD selector only for visible objects, so the
     hysteresis state (current level) is frozen for the whole culled interval;
     LOD-first runs it every frame and the state stays live. Hysteresis is
     path-dependent, so at an identical recovery frame the two pipelines can
     emit different levels. With margin 0 both reduce to the stateless pick
     and the divergence disappears.

   Metrics per run (one object, F frames), counted at each 0 -> 1 recovery:
     recoveries R
     target            = stateless pick_level(px) at the recovery frame
     stale bands       = |emitted - target|  (distance from what a selector
                         without hysteresis would choose on that frame)
     screen pop / jump = |emitted - last visible level| >= 1 / >= 2
     visible jumps     = any visible frame whose level moves >= 2 bands from
                         the previous visible frame (a multi-band on-screen
                         skip, e.g. the frozen pipeline snapping to target)
     divergence        = recovery where the two pipelines emit different
                         levels at the same px
   jump_rate = screen_jumps / R, divergence_rate = divergences / R
   (rate is na, printed -1, when R == 0). */
#include <stdio.h>
#include <stdlib.h>

#include "lod_core.h"

#define MAXF 64

enum order { CULL_FIRST = 0, LOD_FIRST = 1 };

struct stats {
    int cull_tests;
    int lod_evals;
    int recoveries;
    int screen_pops;
    int screen_jumps;
    int visible_jumps;
    int stale_total;
    int stale_max;
    int final_level;
    int recover_level[MAXF];   /* emitted level at each recovery event */
};

static struct stats simulate(enum order order, const float* px, const int* vis,
                             int frames, const float* thresholds, int n_levels,
                             float margin) {
    struct stats st;
    st.cull_tests = st.lod_evals = 0;
    st.recoveries = st.screen_pops = st.screen_jumps = 0;
    st.visible_jumps = st.stale_total = st.stale_max = 0;
    st.final_level = -1;
    for (int i = 0; i < MAXF; i++) st.recover_level[i] = -1;

    int current = pick_level(px[0], thresholds, n_levels);  /* warm spawn state */
    int last_visible = current;
    for (int f = 0; f < frames; f++) {
        int level;
        int recovered = 0;
        if (order == CULL_FIRST) {
            st.cull_tests++;
            if (vis[f]) {
                if (f > 0 && !vis[f - 1]) recovered = 1;
                st.lod_evals++;
                /* selector skipped while hidden: `current` stays frozen */
                level = pick_level_hyst(px[f], thresholds, n_levels, current, margin);
                current = level;
            } else {
                level = current;
            }
        } else {
            st.lod_evals++;  /* selector runs every frame, even while hidden */
            level = pick_level_hyst(px[f], thresholds, n_levels, current, margin);
            current = level;
            st.cull_tests++;
            if (vis[f] && f > 0 && !vis[f - 1]) recovered = 1;
        }
        if (vis[f]) {
            int d = abs(level - last_visible);
            if (d >= 2) st.visible_jumps++;
            if (recovered) {
                int target = pick_level(px[f], thresholds, n_levels);
                int stale = abs(level - target);
                st.recover_level[st.recoveries] = level;
                st.recoveries++;
                st.stale_total += stale;
                if (stale > st.stale_max) st.stale_max = stale;
                if (d >= 1) st.screen_pops++;
                if (d >= 2) st.screen_jumps++;
            }
            last_visible = level;
        }
        st.final_level = level;
    }
    return st;
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

static double rate(int num, int den) {
    return den == 0 ? -1.0 : (double)num / (double)den;
}

static int divergences(const struct stats* a, const struct stats* b) {
    int d = 0;
    for (int i = 0; i < a->recoveries; i++)
        if (a->recover_level[i] != b->recover_level[i]) d++;
    return d;
}

static void report(const char* tag, const struct stats* s) {
    printf("%s: cull=%d lod_eval=%d R=%d pops=%d jumps=%d vis_jumps=%d "
           "stale_sum=%d stale_max=%d jump_rate=%.3f\n",
           tag, s->cull_tests, s->lod_evals, s->recoveries,
           s->screen_pops, s->screen_jumps, s->visible_jumps,
           s->stale_total, s->stale_max, rate(s->screen_jumps, s->recoveries));
}

int main(void) {
    static const float th[3] = { 200.0f, 50.0f, 10.0f };
    const int nlev = 3;
    const float margin = 10.0f;

    /* scenario A: long occlusion, object recedes while hidden, recovers at
       px 55 (stateless target level 1), just inside the level-1 margin band.
       cull-first snaps to target 1 (1-band screen pop); LOD-first is margin-
       held at 2 and screen-jumps two bands from its last visible level 0. */
    #define FA (12)
    float pxA[FA] = { 300, 300, 300,
                       45,  20,   8,   8,   8,   8,   8,
                       55,  55 };
    int   visA[FA] = { 1, 1, 1,
                       0, 0, 0, 0, 0, 0, 0,
                       1, 1 };
    struct stats aA = simulate(CULL_FIRST, pxA, visA, FA, th, nlev, margin);
    struct stats bA = simulate(LOD_FIRST,  pxA, visA, FA, th, nlev, margin);
    int dA = divergences(&aA, &bA);
    report("A_recede/cull_first", &aA);
    report("A_recede/lod_first",  &bA);
    printf("A divergence_rate=%.3f\n", rate(dA, aA.recoveries));
    check("A_work_cf_skips_hidden", aA.lod_evals == 5 && aA.cull_tests == FA);
    check("A_work_lf_every_frame",  bA.lod_evals == FA && bA.cull_tests == FA);
    check("A_one_recovery",         aA.recoveries == 1 && bA.recoveries == 1);
    check("A_diverges",             dA == 1);
    check("A_cf_snaps_to_target",   aA.recover_level[0] == 1 &&   /* target */
                                    aA.stale_max == 0);
    check("A_lf_margin_held",       bA.recover_level[0] == 2 &&   /* one band stale */
                                    bA.stale_max == 1);
    check("A_screen_jump_lf_only",  aA.screen_jumps == 0 && aA.screen_pops == 1 &&
                                    bA.screen_jumps == 1);

    /* scenario B: long occlusion, object approaches while hidden, recovers
       at px 205 (target 0), inside the top margin band. pick_level_hyst only
       tests the threshold adjacent to `current`, so the frozen pipeline is
       held at level 2 even though it is two bands stale: the recovery frame
       changes nothing on screen, and the multi-band 2 -> 0 skip is deferred
       to the next frame once px clears the margin. LOD-first walks 2 -> 1
       offscreen, recovers at 1, and reaches 0 in a single-band step. */
    #define FB (12)
    float pxB[FB] = {   8,   8,   8,
                        8,  20,  45, 100, 150, 195, 198,
                      205, 215 };
    int   visB[FB] = { 1, 1, 1,
                       0, 0, 0, 0, 0, 0, 0,
                       1, 1 };
    struct stats aB = simulate(CULL_FIRST, pxB, visB, FB, th, nlev, margin);
    struct stats bB = simulate(LOD_FIRST,  pxB, visB, FB, th, nlev, margin);
    int dB = divergences(&aB, &bB);
    report("B_approach/cull_first", &aB);
    report("B_approach/lod_first",  &bB);
    printf("B divergence_rate=%.3f\n", rate(dB, aB.recoveries));
    check("B_diverges",             dB == 1);
    check("B_cf_held_then_skips",   aB.recover_level[0] == 2 &&   /* margin-held, 2 bands stale */
                                    aB.stale_max == 2 &&
                                    aB.screen_pops == 0 &&         /* no change on the recovery frame */
                                    aB.visible_jumps == 1);        /* 2 -> 0 skip lands one frame late */
    check("B_lf_smooth_one_band",   bB.recover_level[0] == 1 &&
                                    bB.stale_max == 1 &&
                                    bB.visible_jumps == 0 &&
                                    bB.screen_jumps == 0);
    check("B_converge",             aB.final_level == 0 && bB.final_level == 0);

    /* scenario C: short occlusion, static size: nothing to diverge on. */
    #define FC (8)
    float pxC[FC] = { 300, 300, 300, 300, 300, 300, 300, 300 };
    int   visC[FC] = { 1,   1,   0,   0,   0,   1,   1,   1 };
    struct stats aC = simulate(CULL_FIRST, pxC, visC, FC, th, nlev, margin);
    struct stats bC = simulate(LOD_FIRST,  pxC, visC, FC, th, nlev, margin);
    report("C_static/cull_first", &aC);
    report("C_static/lod_first",  &bC);
    check("C_no_divergence", divergences(&aC, &bC) == 0);
    check("C_no_jump",       aC.screen_jumps == 0 && bC.screen_jumps == 0);
    check("C_rates_zero",    rate(aC.screen_jumps, aC.recoveries) == 0.0 &&
                             rate(bC.screen_jumps, bC.recoveries) == 0.0);

    /* scenario D: margin 0 on both motion traces -> stateless picks, the
       ordering effect vanishes. Hysteresis is what makes ordering matter. */
    struct stats aDA = simulate(CULL_FIRST, pxA, visA, FA, th, nlev, 0.0f);
    struct stats bDA = simulate(LOD_FIRST,  pxA, visA, FA, th, nlev, 0.0f);
    struct stats aDB = simulate(CULL_FIRST, pxB, visB, FB, th, nlev, 0.0f);
    struct stats bDB = simulate(LOD_FIRST,  pxB, visB, FB, th, nlev, 0.0f);
    report("D_nomarg_A/cull_first", &aDA);
    report("D_nomarg_A/lod_first",  &bDA);
    check("D_no_hyst_no_divergence",
          divergences(&aDA, &bDA) == 0 && divergences(&aDB, &bDB) == 0);
    check("D_no_hyst_no_stale",
          aDA.stale_max == 0 && bDA.stale_max == 0 &&
          aDB.stale_max == 0 && bDB.stale_max == 0);

    /* scenario E: never occluded: R == 0 (rate na), work identical. */
    #define FE (5)
    float pxE[FE] = { 300, 300, 300, 300, 300 };
    int   visE[FE] = { 1, 1, 1, 1, 1 };
    struct stats aE = simulate(CULL_FIRST, pxE, visE, FE, th, nlev, margin);
    struct stats bE = simulate(LOD_FIRST,  pxE, visE, FE, th, nlev, margin);
    report("E_visible/cull_first", &aE);
    report("E_visible/lod_first",  &bE);
    check("E_rate_na",      rate(aE.screen_jumps, aE.recoveries) < 0.0);
    check("E_same_work",    aE.cull_tests == bE.cull_tests &&
                            aE.lod_evals == bE.lod_evals);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
