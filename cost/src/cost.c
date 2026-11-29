
/* cost: HZB build cost vs. culling benefit, per region, and the net.
 *
 * Units: one pixel-op = one full-res pixel read/write in the pyramid.
 * A shaded pixel costs S pixel-ops (S is the hardware-dependent ratio between
 * shading and a min-reduce texel). All costs below are in pixel-ops.
 *
 *   P = region pixels, L = levels (L = ceil(log2(max(W,H))) + 1 reaches 1x1)
 *
 *   B = P * (1 + k * (1 - 4^(1-L)) / 3) + L * F          build cost
 *       level 0 copies the existing full-res depth buffer: P
 *       levels 1..L-1 are 2x2 min-reductions: P/4 + P/16 + ... = P/3
 *       k = cost of a reduce op relative to a pixel, F = fixed per-level setup
 *
 *   C = a * P * S + v                                     draw cost of one object
 *       a = fraction of the region's screen area the object covers
 *       v = vertex/setup cost per draw
 *
 *   G = N * C * h                                        gross saving
 *       N = objects tested in the region, h = fraction actually occluded
 *
 *   Net = G - B;  HZB pays off iff Net > 0, i.e. iff
 *       h > h* = B / (N * C)                             break-even hit rate
 *
 * Assumption: the region's full-res depth already exists (main pass), so only
 * the copy is charged. For a fresh depth prepass add P. Regions are modelled
 * independently; per-tile pyramids pay F per tile.
 */
#include <stdio.h>
#include <math.h>

typedef struct {
    int   W, H;        /* region resolution: P = W*H */
    int   L;           /* levels, covers down to 1x1 */
    float k;           /* reduce op multiplier vs a pixel */
    float F;           /* fixed per-level setup, pixel-ops */
    int   N;           /* objects tested in the region */
    float a;           /* avg screen-cover fraction per object */
    float h;           /* occluded fraction (depth-test hit rate) */
    float S;           /* shaded pixel cost, pixel-ops */
    float v;           /* per-draw vertex/setup cost, pixel-ops */
} Scene;

static float pixels(const Scene* s) { return (float)s->W * (float)s->H; }

/* sum of P/4^j for j = 1..L-1 */
static float reduce_sum(int L) {
    if (L <= 1) return 0.0f;
    return (1.0f - powf(4.0f, 1.0f - (float)L)) / 3.0f;
}

static float build_cost(const Scene* s) {
    return pixels(s) * (1.0f + s->k * reduce_sum(s->L)) + (float)s->L * s->F;
}

static float object_cost(const Scene* s) { return s->a * pixels(s) * s->S + s->v; }

static float gross_saving(const Scene* s) { return (float)s->N * object_cost(s) * s->h; }

static float net_gain(const Scene* s) { return gross_saving(s) - build_cost(s); }

/* fraction of the region's own draw cost recovered, and break-even h */
static float saving_share(const Scene* s) {
    float total = (float)s->N * object_cost(s);
    return total > 0.0f ? gross_saving(s) / total : 0.0f;
}
static float break_even_h(const Scene* s) {
    float total = (float)s->N * object_cost(s);
    return total > 0.0f ? build_cost(s) / total : INFINITY;
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

/* one tier: full 1080p pyramid, N objects, given occlusion hit rate */
static Scene tier(float h) {
    Scene s = {
        .W = 1920, .H = 1080, .L = 11,
        .k = 1.0f, .F = 5000.0f,
        .N = 3000, .a = 0.001f,
        .S = 20.0f, .v = 4000.0f,
    };
    s.h = h;
    return s;
}

static void report(const char* name, const Scene* s) {
    printf("%-8s h=%.3f h*=%.3f  B=%9.0f  G=%9.0f  Net=%+9.0f  "
           "gross/draw=%+.1f%%  %s\n",
           name, s->h, break_even_h(s), build_cost(s), gross_saving(s),
           net_gain(s), 100.0f * saving_share(s),
           net_gain(s) > 0.0f ? "ON" : "OFF");
}

int main(void) {
    Scene high = tier(0.45f);    /* dense interior / city block seen from street */
    Scene med  = tier(0.10f);    /* mixed: buildings with open sky/gaps */
    Scene low  = tier(0.01f);    /* open terrain / sky-dominant, almost nothing hides */

    puts("-- three occlusion tiers, full 1080p --");
    report("high", &high);
    report("medium", &med);
    report("low", &low);
    check("high_on", net_gain(&high) > 0.0f);
    check("medium_on", net_gain(&med) > 0.0f);
    check("low_off", net_gain(&low) < 0.0f);

    /* build cost does not depend on how much is occluded */
    check("build_indep_of_h", build_cost(&high) == build_cost(&low));
    /* monotone: more occlusion can only help */
    check("net_monotone_in_h", net_gain(&low) < net_gain(&med) && net_gain(&med) < net_gain(&high));
    /* break-even matches the sign flip exactly */
    Scene at = tier(break_even_h(&high));
    check("break_even_zero", fabsf(net_gain(&at)) < 1.0f);
    /* build scales with P when fixed cost is removed; L terms are geometric */
    Scene g = high; g.F = 0.0f; g.L = 3; g.k = 1.0f;
    check("geom_sum_L3", fabsf(build_cost(&g) - pixels(&g) * 1.3125f) < 1.0f);
    Scene big = high; big.W *= 2; big.H *= 2; big.F = 0.0f;
    check("build_quadratic_in_res", fabsf(build_cost(&big) - 4.0f * build_cost(&high) +
                                          4.0f * (float)high.L * high.F) < 1.0f);

    /* ---- per-region, not global ---- */
    /* two half-res tiles; on-screen scale assumed 1 so region px == screen px */
    Scene hi_tile = {
        .W = 960, .H = 540, .L = 10, .k = 1.0f, .F = 5000.0f,
        .N = 750, .a = 0.001f, .h = 0.50f, .S = 20.0f, .v = 4000.0f,
    };
    Scene lo_tile = hi_tile; lo_tile.h = 0.005f;
    puts("\n-- two tiles of the same frame --");
    report("tile-hi", &hi_tile);
    report("tile-lo", &lo_tile);
    check("tile_hi_on", net_gain(&hi_tile) > 0.0f);
    check("tile_lo_off", net_gain(&lo_tile) < 0.0f);

    /* Global "on" builds a pyramid for every tile, so its cost is the sum of
       the tile builds and its gain the sum of the tile gains. Per-region pays
       only for the tiles it enables. The difference is exactly the net lost
       on the tile(s) that should have stayed off. */
    float global_on = net_gain(&hi_tile) + net_gain(&lo_tile);
    float regional  = net_gain(&hi_tile);
    printf("global_on=%+.0f  regional=%+.0f  recovered=%+.0f "
           "(= -net of skipped tile-lo)\n",
           global_on, regional, regional - global_on);
    check("global_on_is_positive", global_on > 0.0f);
    check("regional_beats_global", regional > global_on);
    check("waste_equals_negative_net", fabsf((regional - global_on) + net_gain(&lo_tile)) < 1.0f);

    /* A whole-frame decision is the sum over regions: global-on builds a
       pyramid in every tile. If that sum is negative the switch stays off and
       a profitable tile is forfeited; the region-level sum keeps it. */
    Scene few = hi_tile;   few.N = 400;   few.h = 0.15f;    /* marginally dense tile */
    Scene many_open = lo_tile; many_open.N = 900; many_open.h = 0.0f;
    float global_on_net = net_gain(&few) + net_gain(&many_open);
    float regional_net = net_gain(&few);                     /* open tile stays off */
    printf("few_net=%+.0f  many_net=%+.0f  global_on_net=%+.0f  regional_net=%+.0f\n",
           net_gain(&few), net_gain(&many_open), global_on_net, regional_net);
    check("few_region_on", net_gain(&few) > 0.0f);
    check("open_region_off", net_gain(&many_open) < 0.0f);
    check("global_off_misses_gain", global_on_net < 0.0f);
    check("regional_recovers", regional_net > 0.0f && regional_net > global_on_net);

    /* fixed per-level cost can flip a marginal region */
    Scene cheap = med; cheap.F = 0.0f;
    Scene dear = med; dear.F = 50000.0f;
    check("fixed_cost_matters", net_gain(&cheap) > net_gain(&dear));

    /* nothing to test -> never worth building */
    Scene empty = high; empty.N = 0;
    check("empty_off", net_gain(&empty) < 0.0f);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
