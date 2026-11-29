
/* flicker: estimate missed-draw rate from flicker (present-absent-present)
 * events, separated from camera-pan screen in/out flickers by occlusion
 * history. Simulation + classifier + estimator, three occlusion levels.
 *
 * observer model: per object per frame the observer sees the drawn bit and
 * knows whether the object was occluded (visible in the video); it does NOT
 * know whether a non-drawn object was off-screen or dropped.
 *
 * rules:
 *   R0  a 1-0-1 gap whose middle frame is occluded is correct culling,
 *       not a flicker.
 *   R2  remaining flickers cannot be told apart frame-by-frame; classify
 *       by object history: ever-occluded -> missed-draw, never -> pan.
 *   EST a missed draw is only observable on an "open triple" (drawn at
 *       t-1 and t+1, not occluded at t), so p_hat = flickers / open
 *       triples, with pan contamination subtracted using the flicker
 *       rate of never-occluded objects. */
#include <stdio.h>
#include <math.h>

#define M_OBJ 240
#define T_FRAMES 20000
#define P_MISS 0.02   /* ground-truth missed-draw probability per visible frame */

static unsigned long long rng_state = 0x9e3779b97f4a7c15ull;
static double rnd(void) {   /* xorshift64 -> [0,1) */
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return (rng_state >> 11) * (1.0 / 9007199254740992.0);
}

typedef struct {
    const char* name;
    double prone_frac;  /* fraction of objects that can be occluded at all */
    double occ_enter;   /* per-frame prob of entering an occlusion episode */
    double occ_stay;    /* per-frame prob of staying occluded */
} Level;

/* camera pan: bursts of fast translation toggle on-screen state near edges */
#define PAN_START 0.004
#define PAN_STAY  0.90
#define PAN_FLIP  0.25
#define DRIFT     0.0005  /* slow on-screen drift outside bursts */

typedef struct {
    long true_miss;        /* missed draws that really happened */
    long true_miss_seen;   /* of those, ones that formed an observable flicker */
    long flick_miss;       /* flickers classified as missed-draw */
    long flick_pan;        /* flickers classified as camera pan */
    long open_miss;        /* open triples on ever-occluded objects */
    long open_pan;         /* open triples on never-occluded objects */
    long ever_occluded;    /* objects with at least one occlusion episode */
} Stats;

static int run_level(const Level* lv, Stats* st) {
    static unsigned char onscreen[M_OBJ], occluded[M_OBJ], ever_occ[M_OBJ], prone[M_OBJ];
    static unsigned char hist[M_OBJ][2];  /* drawn at t-2, t-1 */
    static unsigned char occ_prev[M_OBJ]; /* occluded at t-1 */
    static long miss_at[M_OBJ];           /* missed draw pending flicker check */
    int pan = 0;

    for (int i = 0; i < M_OBJ; i++) {
        onscreen[i] = rnd() < 0.5;
        occluded[i] = 0;
        ever_occ[i] = 0;
        prone[i] = rnd() < lv->prone_frac;
        hist[i][0] = hist[i][1] = 0;
        occ_prev[i] = 0;
        miss_at[i] = -1;
    }

    for (int t = 0; t < T_FRAMES; t++) {
        if (!pan && rnd() < PAN_START) pan = 1;
        else if (pan && rnd() >= PAN_STAY) pan = 0;

        for (int i = 0; i < M_OBJ; i++) {
            /* on-screen state: fast toggling during pans, slow drift else */
            double flip = pan ? PAN_FLIP : DRIFT;
            if (rnd() < flip) onscreen[i] ^= 1;

            /* occlusion episodes, only on occlusion-prone objects */
            if (prone[i]) {
                if (!occluded[i] && rnd() < lv->occ_enter) occluded[i] = 1;
                else if (occluded[i] && rnd() >= lv->occ_stay) occluded[i] = 0;
            }
            if (occluded[i]) ever_occ[i] = 1;

            int visible = onscreen[i] && !occluded[i];

            /* renderer: drops a visible object with prob P_MISS,
               but only on occlusion-prone objects (the culler's bug) */
            int drawn = visible;
            if (visible && prone[i] && rnd() < P_MISS) {
                drawn = 0;
                st->true_miss++;
                miss_at[i] = t;
            }

            /* frame t-1 is the center of a triple now complete at t */
            if (t >= 2 && hist[i][1] && drawn && !occ_prev[i]) {
                /* open triple: a gap at t-1 would have been observable */
                if (ever_occ[i]) st->open_miss++;
                else st->open_pan++;
                if (!hist[i][0]) {   /* 1-0-1 flicker centered at t-1 */
                    if (ever_occ[i]) st->flick_miss++;
                    else st->flick_pan++;
                    if (miss_at[i] == t - 1) st->true_miss_seen++;
                }
            }
            hist[i][1] = hist[i][0];
            hist[i][0] = (unsigned char)drawn;
            occ_prev[i] = (unsigned char)occluded[i];
        }
    }

    for (int i = 0; i < M_OBJ; i++)
        if (ever_occ[i]) st->ever_occluded++;
    return 0;
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

int main(void) {
    static const Level levels[3] = {
        { "low",  0.30, 0.010, 0.90 },   /* ~9%  of prone frames occluded */
        { "mid",  0.60, 0.030, 0.88 },   /* ~20% */
        { "high", 0.90, 0.100, 0.80 },   /* ~33% */
    };
    static Stats st[3];

    for (int k = 0; k < 3; k++) run_level(&levels[k], &st[k]);

    printf("level  ever_occ  true_miss  seen  flick_miss  flick_pan  p_hat    p_hat_corr  err%%   err_corr%%\n");
    for (int k = 0; k < 3; k++) {
        Stats* s = &st[k];
        /* raw estimator: flickers on ever-occluded objects / open triples */
        double p_hat = (double)s->flick_miss / s->open_miss;
        /* corrected: subtract pan contamination, rate calibrated on
           never-occluded objects' open triples */
        double pan_rate = (double)s->flick_pan / s->open_pan;
        double p_corr = p_hat - pan_rate;
        double err = (p_hat - P_MISS) / P_MISS * 100.0;
        double err_c = (p_corr - P_MISS) / P_MISS * 100.0;
        printf("%-5s %8ld  %9ld  %4ld  %10ld  %10ld  %.5f  %.5f     %+6.2f  %+6.2f\n",
               levels[k].name, s->ever_occluded, s->true_miss, s->true_miss_seen,
               s->flick_miss, s->flick_pan, p_hat, p_corr, err, err_c);
    }

    /* self-checks: estimator must recover P_MISS within tolerance */
    for (int k = 0; k < 3; k++) {
        double p_hat = (double)st[k].flick_miss / st[k].open_miss;
        double pan_rate = (double)st[k].flick_pan / st[k].open_pan;
        double p_corr = p_hat - pan_rate;
        char name[40];
        snprintf(name, sizeof name, "raw_within_15pct_%s", levels[k].name);
        check(name, fabs(p_hat - P_MISS) / P_MISS < 0.15);
        snprintf(name, sizeof name, "corr_within_10pct_%s", levels[k].name);
        check(name, fabs(p_corr - P_MISS) / P_MISS < 0.10);
        snprintf(name, sizeof name, "pan_flickers_seen_%s", levels[k].name);
        check(name, st[k].flick_pan > 0);
    }

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
