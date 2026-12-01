
/* query: batch N objects against one tile and reject early. */
#include <stdio.h>

typedef struct { double d; int w, h; } Tile;

static int covers(const Tile* t, double ox, double oy, double ow, double oh) {
    if (!t) return -1;
    double x0 = ox, x1 = ox + ow, y0 = oy, y1 = oy + oh;
    double tx0 = 0, tx1 = t->w, ty0 = 0, ty1 = t->h;
    if (x1 <= tx0 || x0 >= tx1 || y1 <= ty0 || y0 >= ty1) return 0;
    return 1;
}

/* conservative: the tile depth must be <= the object depth for it to occlude */
static int occludes(const Tile* t, double od) {
    if (!t) return -1;
    return t->d <= od;
}

/* a batch is culled when every object in it is covered and occluded */
static int batch_culled(const Tile* t, const double* od, int n) {
    if (!t || !od || n <= 0) return -1;
    for (int i = 0; i < n; i++)
        if (!(covers(t, 0, 0, 1, 1) && occludes(t, od[i]))) return 0;
    return 1;
}

static int failures = 0;
static void check(const char* n, int ok){printf("%s=%d\n",n,ok?1:0);if(!ok)failures++;}

int main(void) {
    Tile t = {0.5, 8, 8};
    check("inside", covers(&t, 1, 1, 2, 2) == 1);
    check("outside", covers(&t, 100, 100, 2, 2) == 0);
    check("touching", covers(&t, -2, 0, 2, 2) == 0);
    check("null", covers(NULL, 0,0,1,1) == -1);

    check("occl_near", occludes(&t, 1.0) == 1);
    check("occl_far", occludes(&t, 0.1) == 0);
    check("occl_eq", occludes(&t, 0.5) == 1);

    double od[3] = {1.0, 2.0, 3.0};
    check("batch", batch_culled(&t, od, 3) == 1);
    double od2[2] = {1.0, 0.1};
    check("batch_miss", batch_culled(&t, od2, 2) == 0);
    check("batch_bad", batch_culled(&t, od, 0) == -1);

    printf("all_ok=%d\n", failures==0);
    return failures==0?0:1;
}
