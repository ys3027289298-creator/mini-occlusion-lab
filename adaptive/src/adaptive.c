
/* adaptive.c: the aggressiveness map and the per-frame feature measure.
 *
 * One code path serves both scenes. There is no `if (indoor)` anywhere:
 * the scene enters through two measured features, they collapse into one
 * scalar s, and s drives three outputs monotonically. A corridor and a
 * plain running this file differ only in the numbers the features return.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "adaptive.h"

/* clamp, treating NaN as the conservative end (0) so bad input never
 * accidentally buys an aggressive policy. */
static float clamp01(float x) {
    if (!(x == x)) return 0.0f;
    if (x < 0.0f) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}

/* segment endpoints may be given in either order; keep the map monotone */
static float ramp(float x, float lo, float hi) {
    float d = hi - lo;
    if (fabsf(d) < 1e-6f) return x >= hi ? 1.0f : 0.0f;
    return clamp01((x - lo) / d);
}

float ad_e_phi(float phi) {
    return ramp(phi, A_PHI_0, A_PHI_1);
}

float ad_e_m(float m) {
    /* displacement: high movement means per-frame occlusion data is stale,
     * so the static-occluder contribution is muted. M_1 < M_0. */
    return ramp(m, A_M_0, A_M_1);
}

float ad_aggression(const SceneFeatures* f) {
    if (!f) return 0.0f;
    /* product, not sum: s is high only when BOTH features allow it. A scene
     * with heavy occlusion but fast motion is not safe to cull aggressively,
     * and a static scene with nothing occluding has nothing to cull. */
    return clamp01(ad_e_phi(f->phi) * ad_e_m(f->m));
}

/* The three-segment map, written as the piecewise expressions it is:
 *
 *   s in [0, 0.25)   margin = 2.0 - 4.0*s    level = 3 - floor(4*s)   occ = 0
 *   s in [0.25, .75] margin = 1.3 - 1.2*s    level = 3 - floor(4*s)   occ = 1
 *   s in (0.75, 1]   margin = 1.15 - 1.0*s   level = 3 - floor(4*s)   occ = 1
 *
 * margin is continuous at both joints (1.0 and 0.4) and decreasing
 * throughout, from 2.0 down to 0.15. level is one monotone expression that
 * walks 3,2,1,0 across the four quarter-steps of s: each level is twice the
 * texel footprint of the last, so the query coarsens exactly as the scene
 * gets safer to coarsen. occlusion turns on at the first breakpoint and
 * never turns back off as s rises.
 */
int cull_policy(const SceneFeatures* f, CullPolicy* out) {
    if (!out) return -1;
    memset(out, 0, sizeof(*out));
    float s = ad_aggression(f);
    out->s = s;
    out->e_phi = f ? ad_e_phi(f->phi) : 0.0f;
    out->e_m = f ? ad_e_m(f->m) : 0.0f;

    /* margin: three segments, joined at s = 0.25 and s = 0.75 */
    if (s < A_S_OCC)            out->margin = 2.0f  - 4.0f * s;
    else if (s <= A_S_FULL)     out->margin = 1.3f  - 1.2f * s;
    else                        out->margin = 1.15f - 1.0f * s;
    if (out->margin < A_MARGIN_MIN) out->margin = A_MARGIN_MIN;
    if (out->margin > A_MARGIN_MAX) out->margin = A_MARGIN_MAX;

    /* query level: one monotone map, floored to an octave, clamped */
    int lvl = A_LEVEL_COARSE - (int)floorf(4.0f * s);
    if (lvl < A_LEVEL_FINE)   lvl = A_LEVEL_FINE;
    if (lvl > A_LEVEL_COARSE) lvl = A_LEVEL_COARSE;
    out->level = lvl;

    out->occlusion = (s >= A_S_OCC) ? 1 : 0;
    return 0;
}

float cull_test_depth(const CullPolicy* p, float min_scene_depth) {
    if (!p) return min_scene_depth;
    /* Aggressive means a bigger margin, i.e. a *more permissive* (shallower)
     * depth test: more boxes pass as occluded. The margin is subtracted from
     * the nearest non-occluder depth so a box must be clearly behind it. */
    return min_scene_depth - p->margin;
}

/* Distance culling is always on and always cheap; it is the one thing an
 * open plain can use. HZB is spent only when s says it will pay. */
int cull_should_query(const CullPolicy* p, float box_depth, float distance_cut) {
    if (!p) return 0;
    if (box_depth > distance_cut) return 0;  /* already gone; no depth query */
    return p->occlusion;
}

/* Aggressive s allows a shallower test depth, hence more boxes pass. */
int cull_is_occluded(const CullPolicy* p, float box_depth, float box_min_depth,
                     float distance_cut) {
    if (!p) return 0;
    if (!cull_should_query(p, box_depth, distance_cut)) return 0;
    return box_min_depth > cull_test_depth(p, box_depth);
}

/* median of a small array, in place (n <= CULL_MAX_OBJ, ~64 elements) */
static float median_of(float* v, int n) {
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++)
            if (v[j] < v[i]) { float t = v[i]; v[i] = v[j]; v[j] = t; }
    return n ? v[n / 2] : 0.0f;
}

/* Measure phi and m from one frame.
 *
 * phi is the share of the screen covered by occluders: pure area, no camera
 * model needed. m is the mean world-space per-frame displacement of the
 * objects that have a previous position. World space, not screen space: a
 * rock 60 m ahead moves 0.6 m per frame whether the camera drives at 0.6 or
 * the world scrolls at 0.6, and its screen delta depends on distance in a
 * way that has nothing to do with how stale the occlusion data is. */
int cull_measure(const FrameStats* fr, SceneFeatures* out) {
    if (!fr || !out) return -1;
    if (fr->screen_w <= 0.0f || fr->screen_h <= 0.0f) return -2;
    if (fr->fov_y_rad <= 1e-6f) return -3;

    float screen_px = fr->screen_w * fr->screen_h;
    out->phi = clamp01(fr->occluder_area / screen_px);

    if (fr->n_obj <= 0) {
        /* no objects on screen: nothing can pop, so the motion term
         * contributes the aggressive end. */
        out->m = 0.0f;
        return 0;
    }
    int n = fr->n_obj > CULL_MAX_OBJ ? CULL_MAX_OBJ : fr->n_obj;
    float d[CULL_MAX_OBJ];
    int k = 0;
    for (int i = 0; i < n; i++) {
        if (!fr->obj_valid[i]) continue;
        float dx = fr->obj_x[i] - fr->obj_x_prev[i];
        float dy = fr->obj_y[i] - fr->obj_y_prev[i];
        float dz = fr->obj_z[i] - fr->obj_z_prev[i];
        d[k++] = sqrtf(dx * dx + dy * dy + dz * dz);
    }
    if (k == 0) {
        /* every object is new: no previous frame to difference against.
         * Report the conservative end rather than pretend the scene holds
         * still. */
        out->m = 1e6f;
        return 0;
    }
    /* A tracked object leaving the field and a fresh one entering the same
     * slot can read as a huge jump. The per-frame displacement of real
     * objects in one scene is one order of magnitude, so reject anything
     * past twice the median before averaging. */
    float med = median_of(d, k);
    float cut = 2.0f * med;
    if (cut <= 0.0f) {
        /* the median object did not move, which for a camera in motion is
         * a lost-frame artifact, not a static scene */
        out->m = A_M_0 * 0.5f;
        return 0;
    }
    float sum = 0.0f;
    int used = 0;
    for (int i = 0; i < k; i++)
        if (d[i] <= cut) { sum += d[i]; used++; }
    out->m = used ? sum / (float)used : med;
    return 0;
}
