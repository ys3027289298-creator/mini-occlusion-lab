
/* order: submit queries nearest-first so early rejects help later ones. */
#include <stdio.h>

typedef struct { int id; double depth; } Q;

static void sort_desc(Q* q, int n) {
    for (int i = 1; i < n; i++) {
        Q k = q[i]; int j = i - 1;
        while (j >= 0 && q[j].depth < k.depth) { q[j+1] = q[j]; j--; }
        q[j+1] = k;
    }
}

/* expected rejections saved by sorting, given a pass rate p */
static double saved(int n, double p) {
    if (n <= 0 || p < 0.0 || p > 1.0) return -1.0;
    double s = 0.0, survived = 1.0;
    for (int i = 0; i < n; i++) { s += survived; survived *= p; }
    return s;
}

static int failures = 0;
static void check(const char* n,int ok){printf("%s=%d\n",n,ok?1:0);if(!ok)failures++;}

int main(void) {
    Q q[4] = {{1, 1.0}, {2, 5.0}, {3, 3.0}, {4, 2.0}};
    sort_desc(q, 4);
    check("sorted", q[0].depth == 5.0 && q[3].depth == 1.0);
    check("stable_ids", q[0].id == 2 && q[1].id == 3);

    check("all_pass", saved(3, 1.0) == 3.0);
    check("none_pass", saved(3, 0.0) == 1.0);
    check("half", saved(2, 0.5) > 1.4 && saved(2, 0.5) < 1.6);
    check("bad_p", saved(2, 1.5) < 0.0);
    check("bad_n", saved(0, 0.5) < 0.0);

    printf("all_ok=%d\n", failures==0);
    return failures==0?0:1;
}
