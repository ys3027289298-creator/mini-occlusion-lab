
/* cache: frame-to-frame reuse of visibility results.
 *
 * Invalidation speed. Both object motion and camera motion move the object on
 * screen; once the screen drift reaches the occlusion coherence length lambda
 * (typical distance between occlusion boundaries, in pixels), the cached
 * visibility can flip. Per-frame screen speed for object speed vo and camera
 * speed vc at depth d, focal length f_px, plus camera rotation w (rad/frame):
 *
 *     v_px = f_px * |vo - vc| / d + f_px * w
 *
 * After n reuses the drift is n*v_px, so the probability of crossing a
 * boundary is p(n) = 1 - exp(-n*v_px/lambda). Reusing for T frames is safe
 * while p(T) stays under the error budget e:
 *
 *     T(e) = floor(-ln(1-e) * lambda / v_px)
 *
 * T is per *class*, not per object: the cache key carries a motion class, a
 * class change flushes the whole class (old and new), so no object needs its
 * own lifetime computation. */
#include <stdio.h>
#include <math.h>
#include <stdint.h>

#define NCAT 3
#define INF_F 1e30f

/* ---- scene constants ---------------------------------------------------- */
#define DEPTH_M   20.0f    /* representative object depth                       */
#define FOV_Y     0.9599f  /* 55 degrees, matching the lod module's setup       */
#define SCREEN_H  1080
#define F_PX      (0.5f * (float)SCREEN_H / tanf(FOV_Y * 0.5f)) /* ~46.77 px  */
#define LAMBDA_PX 2048.0f  /* occlusion coherence length: mean gap between      */
                           /* screen-space occlusion boundaries                  */
#define ERR_BUDGET 0.05f   /* acceptable fraction of stale (wrong) reuses        */

/* ---- motion classes ------------------------------------------------------ *
 * The camera moves at one global speed; the class difference comes from the
 * object's own speed. Far static scenery only inherits the camera drift, slow
 * props move at walking pace, bullets outrun the camera by an order of
 * magnitude. */
typedef struct {
    const char* name;
    float vo;      /* object world speed, m/frame                            */
    float vc;      /* camera world speed, m/frame                            */
    float w;       /* camera angular speed, rad/frame                        */
    float share;   /* fraction of objects in this class                      */
} cat_t;

static const cat_t CATS[NCAT] = {
    /* name      vo     vc    w       share */
    { "static",   0.0f, 0.5f, 0.0f,   0.60f },
    { "slow",     1.5f, 0.5f, 0.0f,   0.35f },
    { "fast",    30.0f, 0.5f, 0.0f,   0.05f },
};

/* screen-space drift per frame, pixels */
static float screen_speed(const cat_t* c, float depth) {
    return F_PX * fabsf(c->vo - c->vc) / depth + F_PX * c->w;
}

/* probability that n reuses have carried the object across an occlusion
 * boundary: Poisson crossings with rate v_px/lambda per frame */
static float stale_prob(float v_px, int n) {
    if (n <= 0) return 0.0f;
    return 1.0f - expf(-(float)n * v_px / LAMBDA_PX);
}

/* maximum number of frames a fresh result may be reused for while the stale
 * probability stays inside the error budget. 0 means no reuse at all
 * (one-frame bullets). */
static int valid_ttl(float v_px, float err_budget) {
    if (!(v_px > 0.0f)) return 0x7fffffff;  /* nothing moves: never invalidates */
    float t = -logf(1.0f - err_budget) * LAMBDA_PX / v_px;
    int k = (int)floorf(t);
    return k < 0 ? 0 : k;
}

/* ---- discrete simulation ------------------------------------------------- */
#define N_OBJ   2000
#define N_FRAME 6000
#define P_CHG   0.0001f   /* per-object, per-frame probability of a class change */

static uint64_t rng_state = 0x123456789abcdef0ULL;
static float randf(void) {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return (float)(rng_state >> 11) / (float)(1ULL << 53);
}

typedef struct {
    int hits;
    int queries;
    int flushes;              /* entries removed by class-change flushes        */
    int change_events;        /* number of class changes                        */
    int cat_hits[NCAT];
    int cat_queries[NCAT];
    int cat_flushed[NCAT];    /* entries of this class removed by flushes        */
    int cat_pop[NCAT];        /* query counts per current class, for flush stats */
} sim_stats_t;

static int cat_ttl[NCAT];

/* one simulation pass. ttl_override >= 0 forces a single TTL on every class
 * (the "unified TTL" baseline); allow_change=0 pins class membership. */
static void simulate(int ttl_override, int allow_change, sim_stats_t* st) {
    int age[N_OBJ];
    int cls[N_OBJ];
    int alive[N_OBJ];
    for (int i = 0; i < N_OBJ; i++) { age[i] = 0; alive[i] = 0; cls[i] = 0; }

    /* seed class membership from the population shares */
    float cum[NCAT];
    cum[0] = CATS[0].share;
    for (int c = 1; c < NCAT; c++) cum[c] = cum[c - 1] + CATS[c].share;
    for (int i = 0; i < N_OBJ; i++) {
        float r = randf();
        for (int c = 0; c < NCAT; c++) {
            if (r <= cum[c]) { cls[i] = c; break; }
        }
    }

    for (int f = 0; f < N_FRAME; f++) {
        for (int i = 0; i < N_OBJ; i++) {
            int c = cls[i];

            if (allow_change && randf() < P_CHG) {
                /* object changes class: flush the old and new class buckets,
                 * since neither bucket's entries describe this object anymore */
                int nc = (int)(randf() * (NCAT - 1));
                if (nc >= c) nc++;
                for (int j = 0; j < N_OBJ; j++) {
                    if (alive[j] && (cls[j] == c || cls[j] == nc)) {
                        alive[j] = 0;
                        st->flushes++;
                        st->cat_flushed[cls[j]]++;
                    }
                }
                st->change_events++;
                cls[i] = nc;
                c = nc;
            }

            int ttl = ttl_override >= 0 ? ttl_override : cat_ttl[c];
            st->queries++;
            st->cat_queries[c]++;
            st->cat_pop[c]++;

            if (alive[i] && age[i] < ttl) {
                st->hits++;
                st->cat_hits[c]++;
                age[i]++;
            } else {
                alive[i] = 1;            /* fresh HZB query repopulates the entry */
                age[i] = 0;
            }
        }
    }
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

int main(void) {
    float v[NCAT];
    int ttl[NCAT];
    for (int c = 0; c < NCAT; c++) {
        v[c] = screen_speed(&CATS[c], DEPTH_M);
        ttl[c] = valid_ttl(v[c], ERR_BUDGET);
        cat_ttl[c] = ttl[c];
    }

    /* ---- report 1: invalidation speed and valid frames per class -------- */
    printf("f_px=%.3f lambda_px=%.1f err_budget=%.3f\n", F_PX, LAMBDA_PX, ERR_BUDGET);
    for (int c = 0; c < NCAT; c++) {
        printf("class_%s: vo=%.1f vc=%.1f screen_px_per_frame=%.3f ttl_frames=%d "
               "stale_at_ttl=%.4f stale_at_ttl_plus1=%.4f\n",
               CATS[c].name, CATS[c].vo, CATS[c].vc, v[c], ttl[c],
               stale_prob(v[c], ttl[c]), stale_prob(v[c], ttl[c] + 1));
    }

    /* formula checks: the TTL boundary is exactly the error budget */
    check("static_ttl_longest", ttl[0] > ttl[1] && ttl[1] > ttl[2]);
    check("fast_ttl_is_one_frame", ttl[2] == 0);
    check("ttl_respects_budget",
          stale_prob(v[0], ttl[0]) <= ERR_BUDGET &&
          stale_prob(v[1], ttl[1]) <= ERR_BUDGET &&
          stale_prob(v[2], ttl[2]) <= ERR_BUDGET);
    check("one_more_frame_breaks_budget",
          stale_prob(v[0], ttl[0] + 1) > ERR_BUDGET &&
          stale_prob(v[1], ttl[1] + 1) > ERR_BUDGET &&
          stale_prob(v[2], ttl[2] + 1) > ERR_BUDGET);
    check("still_scene_never_invalidates", valid_ttl(0.0f, ERR_BUDGET) == 0x7fffffff);
    check("tighter_budget_shortens_ttl",
          valid_ttl(v[1], ERR_BUDGET * 0.5f) < ttl[1]);
    check("stale_grows_monotonic",
          stale_prob(v[1], 3) > stale_prob(v[1], 2) &&
          stale_prob(v[1], 0) == 0.0f);
    check("rotation_adds_drift",
          screen_speed(&(cat_t){ "r", 0.0f, 0.0f, 0.01f, 0.0f }, DEPTH_M)
          > screen_speed(&(cat_t){ "t", 0.0f, 0.0f, 0.0f, 0.0f }, DEPTH_M));

    /* ---- report 2: layered cache hit rate -------------------------------- */
    sim_stats_t layered = { 0 };
    simulate(-1, 1, &layered);

    sim_stats_t pinned = { 0 };   /* no class changes: pure TTL behaviour */
    simulate(-1, 0, &pinned);

    printf("layered: frames=%d objects=%d p_change=%.5f\n", N_FRAME, N_OBJ, P_CHG);
    float pinned_avg = 0.0f;
    for (int c = 0; c < NCAT; c++) {
        float hr = (float)pinned.cat_hits[c] / (float)pinned.cat_queries[c];
        pinned_avg += CATS[c].share * hr;
        printf("hitrate_%s=%.4f (ttl=%d)\n", CATS[c].name, hr, ttl[c]);
    }
    float layered_avg = (float)layered.hits / (float)layered.queries;
    printf("hitrate_layered_weighted=%.4f\n", layered_avg);
    printf("hitrate_layered_no_change=%.4f\n", pinned_avg);

    check("hitrate_static_high",
          (float)pinned.cat_hits[0] / (float)pinned.cat_queries[0] > 0.75f);
    check("hitrate_fast_is_zero", pinned.cat_hits[2] == 0);
    check("layered_beats_half", layered_avg > 0.55f);
    check("flushes_cost_vs_pinned", layered_avg < pinned_avg);

    /* unified-TTL baseline: one TTL for every object is wasteful or unsafe.
     * the safe unified choice is the fast class TTL=0, which never reuses;
     * the slow class TTL=5 applied to fast objects exceeds the error budget. */
    sim_stats_t unified = { 0 };
    simulate(ttl[1], 0, &unified);
    float unified_hr = (float)unified.hits / (float)unified.queries;
    float fast_stale = stale_prob(v[2], ttl[1]);
    printf("unified_ttl=%d hitrate=%.4f fast_class_stale_rate=%.4f\n",
           ttl[1], unified_hr, fast_stale);
    check("unified_ttl_violates_budget", fast_stale > ERR_BUDGET);

    /* ---- report 3: class-change invalidation ----------------------------- */
    float flush_per_event = (float)layered.flushes / (float)layered.change_events;
    float flush_ratio = flush_per_event / (float)N_OBJ;
    float extra_traffic = (float)layered.flushes / (float)layered.queries;
    printf("change_events=%d flushed_entries=%d flush_per_event=%.1f "
           "flush_ratio_per_event=%.4f extra_refetch_fraction=%.4f\n",
           layered.change_events, layered.flushes, flush_per_event,
           flush_ratio, extra_traffic);
    for (int c = 0; c < NCAT; c++) {
        printf("flushed_%s=%d pop_queries_%s=%d\n",
               CATS[c].name, layered.cat_flushed[c],
               CATS[c].name, layered.cat_pop[c]);
    }
    check("flush_touches_whole_classes",
          flush_ratio > 0.5f && flush_ratio <= 1.0f);
    check("flushes_observed", layered.change_events > 0 && layered.flushes > 0);
    check("pinned_run_has_no_flush", pinned.flushes == 0);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
