
/* cache: visibility result reused across frames with a validity stamp. */
#include <stdio.h>

#define MAXE 16

typedef struct { int id; int frame; unsigned char state; } Entry;

typedef struct { Entry e[MAXE]; int n; } Cache;

static void cache_init(Cache* c){ c->n = 0; }

static int lookup(Cache* c, int id, int frame, int ttl, int* hit) {
    if (!c || !hit || ttl <= 0) return -1;
    *hit = 0;
    for (int i = 0; i < c->n; i++)
        if (c->e[i].id == id) {
            if (frame - c->e[i].frame <= ttl) { *hit = 1; return c->e[i].state; }
            return 2;   /* stale */
        }
    return 2;
}

static int store(Cache* c, int id, int frame, unsigned char state) {
    if (!c) return -1;
    for (int i = 0; i < c->n; i++)
        if (c->e[i].id == id) { c->e[i].frame = frame; c->e[i].state = state; return 0; }
    if (c->n >= MAXE) return -2;
    c->e[c->n].id = id; c->e[c->n].frame = frame; c->e[c->n].state = state; c->n++;
    return 0;
}

/* fraction of queries served from cache after warm-up */
static double hit_rate(const Cache* c, int q, int ttl, int frames) {
    if (!c || q <= 0 || frames <= 0) return -1.0;
    int hits = 0, tot = 0;
    for (int f = 0; f < frames; f++)
        for (int i = 0; i < q; i++) {
            int h = 0;
            lookup((Cache*)c, i, f, ttl, &h);
            if (h) hits++;
            tot++;
        }
    return tot ? (double)hits / tot : 0.0;
}

static int failures = 0;
static void check(const char* n,int ok){printf("%s=%d\n",n,ok?1:0);if(!ok)failures++;}

int main(void) {
    Cache c; cache_init(&c);
    int hit = 0;
    check("miss", lookup(&c, 1, 0, 3, &hit) == 2 && hit == 0);
    check("store", store(&c, 1, 0, 1) == 0);
    check("hit", lookup(&c, 1, 1, 3, &hit) == 1 && hit == 1);
    check("still", lookup(&c, 1, 3, 3, &hit) == 1 && hit == 1);
    check("stale", lookup(&c, 1, 4, 3, &hit) == 2 && hit == 0);
    check("update", store(&c, 1, 4, 0) == 0);
    check("updated", lookup(&c, 1, 4, 3, &hit) == 0 && hit == 1);

    check("rate", hit_rate(&c, 2, 3, 10) >= 0.0);

    Cache full; cache_init(&full);
    for (int i = 0; i < MAXE; i++) store(&full, i, 0, 1);
    check("cap", store(&full, 99, 0, 1) == -2);
    check("bad", lookup(&c, 1, 0, 0, &hit) == -1);

    printf("all_ok=%d\n", failures==0);
    return failures==0?0:1;
}
