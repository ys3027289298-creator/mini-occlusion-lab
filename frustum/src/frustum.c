
/* frustum: plane tests and aabox visibility. */
#include <stdio.h>
#include <math.h>

typedef struct { float nx, ny, nz, d; } Plane;
typedef struct { float cx, cy, cz, hx, hy, hz; } Box;

/* positive distance means inside this plane */
static float plane_dist(const Plane* p, float x, float y, float z) {
    return p->nx * x + p->ny * y + p->nz * z + p->d;
}

/* 0 = outside, 1 = intersecting, 2 = fully inside */
static int box_vs_plane(const Plane* p, const Box* b) {
    float r = fabsf(p->nx) * b->hx + fabsf(p->ny) * b->hy + fabsf(p->nz) * b->hz;
    float d = plane_dist(p, b->cx, b->cy, b->cz);
    if (d + r < 0.0f) return 0;
    if (d - r > 0.0f) return 2;
    return 1;
}

/* combined test against six planes */
static int box_vs_frustum(const Plane* planes, const Box* b) {
    int worst = 2;
    for (int i = 0; i < 6; i++) {
        int r = box_vs_plane(&planes[i], b);
        if (r == 0) return 0;
        if (r == 1) worst = 1;
    }
    return worst;
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

int main(void) {
    Plane p = { 0.0f, 0.0f, 1.0f, 5.0f };   /* z >= -5 inside */
    Box inside = { 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f };
    check("inside", box_vs_plane(&p, &inside) == 2);

    Box outside = { 0.0f, 0.0f, -20.0f, 1.0f, 1.0f, 1.0f };
    check("outside", box_vs_plane(&p, &outside) == 0);

    Box straddle = { 0.0f, 0.0f, -5.0f, 1.0f, 1.0f, 1.0f };
    check("straddle", box_vs_plane(&p, &straddle) == 1);
    check("straddle_far_side_half", box_vs_plane(&p, &straddle) != 0);

    Plane planes[6];
    for (int i = 0; i < 6; i++) planes[i] = (Plane){ 0.0f, 0.0f, 1.0f, 5.0f };
    check("frustum_inside", box_vs_frustum(planes, &inside) == 2);
    check("frustum_outside", box_vs_frustum(planes, &outside) == 0);

    planes[3] = (Plane){ 0.0f, 0.0f, 1.0f, -100.0f };
    check("one_plane_rejects", box_vs_frustum(planes, &inside) == 0);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
