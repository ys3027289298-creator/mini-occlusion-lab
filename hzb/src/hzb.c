/* hzb: hierarchical depth buffer, build pyramid and query visibility.
 *
 * Convention: standard depth (smaller = nearer), matching glDepthFunc(GL_LESS).
 * Each coarser level keeps the MAXIMUM depth of the samples it covers: the
 * farthest surface in that region.  An occluder whose near face is farther than
 * that max is behind everything in the region, so it is safely culled.  A MIN
 * pyramid here would cull occluders that are actually in front of the nearest
 * sample, which drops visible geometry. */
#include <stdio.h>
#include <string.h>
#include <math.h>

#define MAXDIM 256

/* build a max-depth pyramid: each level takes the maximum of 2x2 children */
static int hzb_build(const float* src, int w, int h, float* levels, int* offsets, int max_levels) {
    if (!src || !levels || !offsets) return -1;
    if (w <= 0 || h <= 0 || w > MAXDIM || h > MAXDIM) return -2;
    int n = 0;
    int cw = w, ch = h;
    offsets[0] = 0;
    memcpy(levels, src, (size_t)w * h * sizeof(float));
    cw = w; ch = h;
    n = 1;
    while ((cw > 1 || ch > 1) && n < max_levels) {
        int nw = cw > 1 ? cw / 2 : 1;
        int nh = ch > 1 ? ch / 2 : 1;
        offsets[n] = offsets[n - 1] + cw * ch;
        const float* prev = levels + offsets[n - 1];
        float* cur = levels + offsets[n];
        for (int y = 0; y < nh; y++) {
            for (int x = 0; x < nw; x++) {
                float m = -1e30f;
                for (int dy = 0; dy < 2; dy++) {
                    for (int dx = 0; dx < 2; dx++) {
                        int sx = x * 2 + dx, sy = y * 2 + dy;
                        if (sx < cw && sy < ch) {
                            float v = prev[sy * cw + sx];
                            if (v > m) m = v;
                        }
                    }
                }
                cur[y * nw + x] = m;
            }
        }
        cw = nw; ch = nh; n++;
    }
    return n;
}

/* conservative occlusion test: a box is visible if any part of it is nearer
   than the depth stored for every texel its screen rect covers.  Walk the
   whole rect at the coarsest level, not just one texel: the rect may span
   several texels, and the far texel does not bound the others. */
static int box_visible(const float* levels, int* offsets, int levels_n,
                       int w, int h, float min_depth,
                       int x0, int y0, int x1, int y1) {
    if (!levels || !offsets || levels_n <= 0) return -1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 >= w) x1 = w - 1;
    if (y1 >= h) y1 = h - 1;
    if (x0 > x1 || y0 > y1) return 1;   /* offscreen counts as visible here */
    /* pick the finest level that still covers the rect in one or few texels */
    int lvl = 0;
    int cw = w, ch = h;
    while (cw > 2 && ch > 2 && lvl < levels_n - 1) { cw /= 2; ch /= 2; lvl++; }
    const float* lv = levels + offsets[lvl];
    int nw = w >> lvl; if (nw < 1) nw = 1;
    int nh = h >> lvl; if (nh < 1) nh = 1;
    int tx0 = x0 >> lvl, ty0 = y0 >> lvl;
    int tx1 = x1 >> lvl, ty1 = y1 >> lvl;
    if (tx0 >= nw) tx0 = nw - 1;
    if (ty0 >= nh) ty0 = nh - 1;
    if (tx1 >= nw) tx1 = nw - 1;
    if (ty1 >= nh) ty1 = nh - 1;
    if (tx0 > tx1 || ty0 > ty1) return 1;
    /* occluded only if the box is behind the stored depth over the whole rect */
    for (int ty = ty0; ty <= ty1; ty++)
        for (int tx = tx0; tx <= tx1; tx++)
            if (min_depth <= lv[ty * nw + tx]) return 1;
    return 0;
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

int main(void) {
    float src[8 * 8];
    for (int i = 0; i < 64; i++) src[i] = 1.0f;
    src[0] = 0.25f;

    static float levels[MAXDIM * MAXDIM];
    int offsets[16];
    int n = hzb_build(src, 8, 8, levels, offsets, 16);
    check("build_levels", n > 1);
    check("level0_is_source", levels[offsets[0]] == 0.25f);

    /* the maximum must propagate up: the far surface bounds every ancestor */
    float top = levels[offsets[n - 1]];
    check("max_propagates", fabsf(top - 1.0f) < 1e-6f);

    /* anything strictly nearer than the max is visible, anything farther is not */
    check("closer_visible", box_visible(levels, offsets, n, 8, 8, 0.1f, 0, 0, 3, 3) == 1);
    check("farther_occluded", box_visible(levels, offsets, n, 8, 8, 2.0f, 0, 0, 3, 3) == 0);

    /* every texel covered: a box at the max depth is still visible (<=) */
    check("equal_depth_visible", box_visible(levels, offsets, n, 8, 8, 1.0f, 0, 0, 3, 3) == 1);

    /* regression: box in front of the near sample but covering a far one.
       Tile {0.25..1.0}: a min pyramid stored 0.25 here and culled the box at
       0.5, although column (3,3) is at depth 1.0 behind it. */
    check("near_sample_does_not_cull", box_visible(levels, offsets, n, 8, 8, 0.5f, 0, 0, 3, 3) == 1);

    /* regression: the rect must be tested over all its texels, not one.
       Left half of the buffer is near (0.25), right half far (1.0).  A box at
       0.5 across the whole screen is visible on the right; sampling only the
       lower-left texel (0.25) would wrongly report it occluded. */
    float src2[8 * 8];
    for (int y = 0; y < 8; y++)
        for (int x = 0; x < 8; x++)
            src2[y * 8 + x] = (x < 4) ? 0.25f : 1.0f;
    int n2 = hzb_build(src2, 8, 8, levels, offsets, 16);
    check("rect_spans_texels", box_visible(levels, offsets, n2, 8, 8, 0.5f, 0, 0, 7, 7) == 1);

    check("bad_dims", hzb_build(src, 0, 8, levels, offsets, 16) == -2);
    check("bad_visible", box_visible(NULL, offsets, n, 8, 8, 1.0f, 0, 0, 3, 3) == -1);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
