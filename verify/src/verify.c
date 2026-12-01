
/* verify: compare a culled frame against the ground-truth visible set. */
#include <stdio.h>

/* returns the number of wrongly culled objects (visible but rejected) */
static int false_culls(const int* truth, const int* got, int n) {
    if (!truth || !got || n <= 0) return -1;
    int miss = 0;
    for (int i = 0; i < n; i++)
        if (truth[i] && !got[i]) miss++;
    return miss;
}

/* wrongly kept objects cost time but no correctness */
static int false_keeps(const int* truth, const int* got, int n) {
    if (!truth || !got || n <= 0) return -1;
    int extra = 0;
    for (int i = 0; i < n; i++)
        if (!truth[i] && got[i]) extra++;
    return extra;
}

/* a frame is correct only when nothing visible was culled */
static int frame_ok(const int* truth, const int* got, int n) {
    int m = false_culls(truth, got, n);
    return m < 0 ? -1 : (m == 0 ? 1 : 0);
}

static int failures = 0;
static void check(const char* n,int ok){printf("%s=%d\n",n,ok?1:0);if(!ok)failures++;}

int main(void) {
    int truth[5] = {1,1,0,0,1};
    int good[5]  = {1,1,0,0,1};
    int miss[5]  = {1,0,0,0,1};
    int extra[5] = {1,1,1,0,1};

    check("no_miss", false_culls(truth, good, 5) == 0);
    check("one_miss", false_culls(truth, miss, 5) == 1);
    check("keep_ok", false_keeps(truth, extra, 5) == 1);
    check("keep_none", false_keeps(truth, good, 5) == 0);

    check("ok", frame_ok(truth, good, 5) == 1);
    check("bad", frame_ok(truth, miss, 5) == 0);
    check("keeps_allowed", frame_ok(truth, extra, 5) == 1);
    check("null", frame_ok(NULL, good, 5) == -1);

    printf("all_ok=%d\n", failures==0);
    return failures==0?0:1;
}
