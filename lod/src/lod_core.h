
/* lod_core.h: pure LOD selection logic, shared by the self-test in lod.c
   and the cull/LOD ordering simulation in order_sim.c. Holds no state. */
#ifndef LOD_CORE_H
#define LOD_CORE_H

#include <math.h>

/* projected pixels of an object of world size s at distance d */
static inline int projected_pixels(float s, float d, float fov_y_rad, int screen_h, float* out) {
    if (s <= 0.0f || d <= 0.0f || fov_y_rad <= 0.0f || screen_h <= 0) return -1;
    float t = tanf(fov_y_rad * 0.5f);
    if (t <= 1e-6f) return -2;
    *out = s * screen_h / (2.0f * d * t);
    return 0;
}

/* pick level: thresholds descending, level 0 is the highest detail */
static inline int pick_level(float px, const float* thresholds, int n_levels) {
    if (!thresholds || n_levels <= 0) return -1;
    for (int i = 0; i < n_levels - 1; i++) {
        if (px >= thresholds[i]) return i;
    }
    return n_levels - 1;
}

/* hysteresis: only switch if the size crossed by more than a margin */
static inline int pick_level_hyst(float px, const float* thresholds, int n_levels, int current, float margin) {
    if (!thresholds || n_levels <= 0) return -1;
    if (current < 0 || current >= n_levels) return pick_level(px, thresholds, n_levels);
    int next = pick_level(px, thresholds, n_levels);
    if (next == current) return current;
    if (fabsf(px - thresholds[next < current ? next : current]) < margin) return current;
    return next;
}

#endif
