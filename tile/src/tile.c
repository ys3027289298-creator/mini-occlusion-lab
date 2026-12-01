
/* tile: bin queries into screen tiles and report the largest bucket. */
#include <stdio.h>

#define TW 8
#define TH 8

static int tile_of(double x, double y, int* tx, int* ty) {
    if (!tx || !ty || x < 0.0 || y < 0.0) return -1;
    int i = (int)(x / TW), j = (int)(y / TH);
    if (i >= TW || j >= TH) return -2;
    *tx = i; *ty = j;
    return 0;
}

static int largest_bucket(const int* counts, int n) {
    if (!counts || n <= 0) return -1;
    int m = 0;
    for (int i = 0; i < n; i++) if (counts[i] > m) m = counts[i];
    return m;
}

/* a bucket is too big when it exceeds the average by a factor */
static int overloaded(int bucket, int total, int ntiles, int factor) {
    if (ntiles <= 0 || factor <= 0 || total < 0) return -1;
    return bucket * ntiles > total * factor;
}

static int failures = 0;
static void check(const char* n,int ok){printf("%s=%d\n",n,ok?1:0);if(!ok)failures++;}

int main(void) {
    int x = 0, y = 0;
    check("t00", tile_of(0.0, 0.0, &x, &y) == 0 && x == 0 && y == 0);
    check("t11", tile_of(9.0, 9.0, &x, &y) == 0 && x == 1 && y == 1);
    check("out", tile_of(1000.0, 0.0, &x, &y) == -2);
    check("neg", tile_of(-1.0, 0.0, &x, &y) == -1);

    int c[4] = {1, 7, 3, 0};
    check("max", largest_bucket(c, 4) == 7);
    check("max_bad", largest_bucket(NULL, 4) == -1);

    check("over", overloaded(7, 11, 4, 2) == 1);
    check("not_over", overloaded(2, 16, 4, 2) == 0);
    check("ov_bad", overloaded(1, 1, 0, 2) == -1);

    printf("all_ok=%d\n", failures==0);
    return failures==0?0:1;
}
