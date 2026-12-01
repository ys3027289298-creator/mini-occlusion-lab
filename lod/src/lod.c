
/* lod: choose a level by projected size, with hysteresis. */
#include <stdio.h>
#include <math.h>

/* projected pixels of an object of world size s at distance d */
static int projected_pixels(float s, float d, float fov_y_rad, int screen_h, float* out) {
    if (s <= 0.0f || d <= 0.0f || fov_y_rad <= 0.0f || screen_h <= 0) return -1;
    float t = tanf(fov_y_rad * 0.5f);
    if (t <= 1e-6f) return -2;
    *out = s * screen_h / (2.0f * d * t);
    return 0;
}

/* pick level: thresholds descending, level 0 is the highest detail */
static int pick_level(float px, const float* thresholds, int n_levels) {
    if (!thresholds || n_levels <= 0) return -1;
    for (int i = 0; i < n_levels - 1; i++) {
        if (px >= thresholds[i]) return i;
    }
    return n_levels - 1;
}

/* hysteresis: only switch if the size crossed by more than a margin */
static int pick_level_hyst(float px, const float* thresholds, int n_levels, int current, float margin) {
    if (!thresholds || n_levels <= 0) return -1;
    if (current < 0 || current >= n_levels) return pick_level(px, thresholds, n_levels);
    int next = pick_level(px, thresholds, n_levels);
    if (next == current) return current;
    if (fabsf(px - thresholds[next < current ? next : current]) < margin) return current;
    return next;
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

int main(void) {
    float px = 0.0f;
    check("px_ok", projected_pixels(1.0f, 10.0f, 1.0f, 1080, &px) == 0);
    check("px_positive", px > 0.0f);

    float near_px = 0.0f, far_px = 0.0f;
    projected_pixels(1.0f, 5.0f, 1.0f, 1080, &near_px);
    projected_pixels(1.0f, 50.0f, 1.0f, 1080, &far_px);
    check("px_falls_with_distance", far_px < near_px);
    check("px_inverse_rule", fabsf(near_px / far_px - 10.0f) < 1e-3f);

    float th[3] = { 200.0f, 50.0f, 10.0f };
    check("level_near", pick_level(300.0f, th, 3) == 0);
    check("level_mid", pick_level(100.0f, th, 3) == 1);
    check("level_far", pick_level(5.0f, th, 3) == 2);
    check("bad_levels", pick_level(100.0f, th, 0) == -1);

    /* hysteresis keeps the current level near a threshold */
    check("hyst_holds", pick_level_hyst(201.0f, th, 3, 1, 10.0f) == 1);
    check("hyst_switches", pick_level_hyst(250.0f, th, 3, 1, 10.0f) == 0);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
