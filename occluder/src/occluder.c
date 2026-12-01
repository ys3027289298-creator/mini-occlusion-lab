
/* occluder: merge small meshes into proxy boxes for the depth pass. */
#include <stdio.h>

typedef struct { double x0,y0,z0,x1,y1,z1; } Box;

static void box_init(Box* b) { b->x0=b->y0=b->z0=1e9; b->x1=b->y1=b->z1=-1e9; }

static int box_add(Box* b, double x, double y, double z) {
    if (!b) return -1;
    if (x < b->x0) b->x0 = x; if (x > b->x1) b->x1 = x;
    if (y < b->y0) b->y0 = y; if (y > b->y1) b->y1 = y;
    if (z < b->z0) b->z0 = z; if (z > b->z1) b->z1 = z;
    return 0;
}

static double box_volume(const Box* b) {
    if (!b || b->x1 < b->x0) return -1.0;
    return (b->x1-b->x0) * (b->y1-b->y0) * (b->z1-b->z0);
}

/* merging is worth it while the proxy stays under a share of the originals */
static int worth_merge(const Box* big, const Box* small, int n, double slack) {
    if (!big || !small || n <= 0 || slack <= 0.0) return -1;
    return box_volume(big) <= box_volume(small) * n * slack;
}

static int failures = 0;
static void check(const char* n,int ok){printf("%s=%d\n",n,ok?1:0);if(!ok)failures++;}

int main(void) {
    Box b; box_init(&b);
    check("empty_vol", box_volume(&b) < 0.0 || box_volume(&b) == 0.0);
    box_add(&b, 0,0,0); box_add(&b, 2,3,4);
    check("vol", box_volume(&b) == 24.0);
    check("add_bad", box_add(NULL, 0,0,0) == -1);

    Box s = {0,0,0,1,1,1};
    check("merge_ok", worth_merge(&b, &s, 8, 4.0) == 1);
    check("merge_no", worth_merge(&b, &s, 2, 1.0) == 0);
    check("merge_bad", worth_merge(&b, &s, 0, 1.0) == -1);

    Box one; box_init(&one); box_add(&one, 5,5,5);
    check("point_vol", box_volume(&one) == 0.0);

    printf("all_ok=%d\n", failures==0);
    return failures==0?0:1;
}
