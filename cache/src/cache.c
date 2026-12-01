
/* cache: visibility results reused across frames.
 *
 * Validity model (replaces the old "computed on frame f, fresh for ttl frames"
 * stamp, which was useless as soon as an object moved):
 *
 *   1. Camera: a cached entry belongs to one camera view. A camera change
 *      alters the frustum (and the projection), so any entry recorded under a
 *      different camera token is invalid.
 *   2. Position: an entry stays valid while the object stays inside a sphere
 *      whose radius is the edge length of one texel of the hierarchy level the
 *      query was made against. The more conservative the query, the coarser
 *      the level, the larger the texel and the reuse radius:
 *
 *          texel_edge(level) = base_texel * 2^level
 *          reuse_radius      = POS_TEXEL_FRACTION * texel_edge
 *
 *      Fraction of one texel: 1.0 means "reuse while the object has moved
 *      less than one texel". A smaller fraction is safer but hits less; a
 *      larger one hits more but may serve a stale result.
 *
 * Jitter suppression: an entry that cannot be reused counts a consecutive
 * failure. A hit resets the counter; refreshing the entry with a freshly
 * computed result does not, since the old result was still unusable that
 * frame. After EVICT_FAIL_LIMIT consecutive failures the entry is evicted,
 * so an object oscillating around a threshold cannot make the cache
 * permanently pay a miss on every query.
 *
 * Everything in here is deterministic: fixed-size linear table, insertion
 * order is the only ordering, no clocks, no random eviction. The same query
 * trajectory replayed twice yields the same hit sequence. */
#include <stdio.h>

#define MAXE 16

/* fraction of a level texel edge used as the position reuse threshold */
#define POS_TEXEL_FRACTION 1.0
/* consecutive invalid lookups before an entry is removed from the cache */
#define EVICT_FAIL_LIMIT   3

typedef struct {
    int id;
    long long cam;          /* camera view this result belongs to */
    double x, y;            /* object position recorded with the result */
    double texel;           /* level texel edge recorded with the result */
    unsigned char state;    /* cached visibility result */
    int fails;              /* consecutive invalid lookups */
} Entry;

typedef struct { Entry e[MAXE]; int n; } Cache;

/* one query of a replayable trajectory */
typedef struct {
    int id;
    long long cam;
    double x, y;
    double texel;
    unsigned char fresh_state;  /* result a real query would return */
} Query;

static void cache_init(Cache* c) { if (c) c->n = 0; }

/* edge length of one texel at pyramid level `level`, given the level-0 edge */
static int texel_edge(double base, int level, double* out) {
    if (!out || base <= 0.0 || level < 0) return -1;
    double e = base;
    for (int i = 0; i < level; i++) e *= 2.0;
    *out = e;
    return 0;
}

/* position reuse radius for a query made against a texel of this edge */
static double reuse_radius(double texel_edge_len) {
    return POS_TEXEL_FRACTION * texel_edge_len;
}

/* strict: displacement must be strictly smaller than the radius */
static int within_radius(double x0, double y0, double x1, double y1, double r) {
    double dx = x1 - x0, dy = y1 - y0;
    return dx * dx + dy * dy < r * r;
}

static Entry* find(Cache* c, int id) {
    for (int i = 0; i < c->n; i++)
        if (c->e[i].id == id) return &c->e[i];
    return NULL;
}

static void evict(Cache* c, int slot) {
    for (int i = slot; i + 1 < c->n; i++) c->e[i] = c->e[i + 1];
    c->n--;
}

/* Look up a visibility result.
 *   hit == 1: the stored state is still valid (same camera, moved under one
 *             texel); its result is returned and the failure counter resets.
 *   hit == 0: no reusable result. If an entry for the id exists it just
 *             accrued a consecutive failure and is evicted at the limit;
 *             otherwise nothing was found. Returns 2 in both cases.
 */
static int lookup(Cache* c, int id, long long cam, double x, double y,
                  double texel_edge_len, int* hit) {
    if (!c || !hit || texel_edge_len <= 0.0) return -1;
    *hit = 0;
    Entry* en = find(c, id);
    if (!en) return 2;

    if (en->cam == cam &&
        within_radius(en->x, en->y, x, y, reuse_radius(texel_edge_len))) {
        *hit = 1;
        en->fails = 0;
        return en->state;
    }

    en->fails++;
    if (en->fails >= EVICT_FAIL_LIMIT)
        evict(c, (int)(en - c->e));
    return 2;   /* stale */
}

/* Record (or refresh) the result of a freshly computed query. A refresh keeps
 * the failure streak: a recompute happens precisely because the cached result
 * was not reusable, and only a successful reuse clears the streak. */
static int store(Cache* c, int id, long long cam, double x, double y,
                 double texel_edge_len, unsigned char state) {
    if (!c || texel_edge_len <= 0.0) return -1;
    Entry* en = find(c, id);
    if (en) {
        en->cam = cam; en->x = x; en->y = y;
        en->texel = texel_edge_len; en->state = state;
        return 0;
    }
    if (c->n >= MAXE) return -2;
    c->e[c->n] = (Entry){ id, cam, x, y, texel_edge_len, state, 0 };
    c->n++;
    return 0;
}

/* Replay a deterministic trajectory: every miss is served with the query's
 * fresh state and stored, so the returned hit/miss sequence reflects the
 * cache policy alone. Replaying the same trajectory on a fresh cache always
 * produces the same sequence. */
static int run_trajectory(Cache* c, const Query* q, int m, int* hits) {
    if (!c || !q || !hits || m <= 0) return -1;
    for (int k = 0; k < m; k++) {
        int hit = 0;
        lookup(c, q[k].id, q[k].cam, q[k].x, q[k].y, q[k].texel, &hit);
        if (!hit)
            store(c, q[k].id, q[k].cam, q[k].x, q[k].y,
                  q[k].texel, q[k].fresh_state);
        hits[k] = hit;
    }
    return 0;
}

/* fraction of queries served from cache over a replayed trajectory */
static double hit_rate(const Query* q, int m) {
    if (!q || m <= 0) return -1.0;
    Cache c; cache_init(&c);
    int hits[64];
    if (m > 64) return -1.0;
    run_trajectory(&c, q, m, hits);
    int n = 0;
    for (int i = 0; i < m; i++) n += hits[i];
    return (double)n / m;
}

static int failures = 0;
static void check(const char* n, int ok) {
    printf("%s=%d\n", n, ok ? 1 : 0);
    if (!ok) failures++;
}

int main(void) {
    Cache c; cache_init(&c);
    int hit = 0;
    double edge = 0.0;

    /* miss on an empty cache, then a stored result is reusable */
    check("miss", lookup(&c, 1, 100, 0.0, 0.0, 8.0, &hit) == 2 && hit == 0);
    check("store", store(&c, 1, 100, 0.0, 0.0, 8.0, 1) == 0);
    check("hit", lookup(&c, 1, 100, 1.0, 0.0, 8.0, &hit) == 1 && hit == 1);

    /* position threshold: less than one texel reuses, one texel does not */
    check("near_hit", lookup(&c, 1, 100, 7.9, 0.0, 8.0, &hit) == 1 && hit == 1);
    check("far_miss", lookup(&c, 1, 100, 8.0, 0.0, 8.0, &hit) == 2 && hit == 0);
    check("diag", lookup(&c, 1, 100, 5.0, 5.0, 8.0, &hit) == 1 && hit == 1);

    /* the threshold scales with the hierarchy level's texel edge */
    check("edge0", texel_edge(8.0, 0, &edge) == 0 && edge == 8.0);
    check("edge2", texel_edge(8.0, 2, &edge) == 0 && edge == 32.0);
    check("edge_bad", texel_edge(8.0, -1, &edge) == -1);

    /* camera change invalidates even when the object did not move */
    Cache cc; cache_init(&cc);
    store(&cc, 7, 100, 0.0, 0.0, 8.0, 1);
    check("cam_miss", lookup(&cc, 7, 200, 0.0, 0.0, 8.0, &hit) == 2 && hit == 0);
    check("cam_same", lookup(&cc, 7, 100, 0.0, 0.0, 8.0, &hit) == 1 && hit == 1);

    /* coarser level: a larger texel makes the same displacement reusable */
    Cache cl; cache_init(&cl);
    store(&cl, 7, 100, 0.0, 0.0, 8.0, 1);
    check("fine_miss", lookup(&cl, 7, 100, 20.0, 0.0, 8.0, &hit) == 2 && hit == 0);
    check("coarse_hit", lookup(&cl, 7, 100, 20.0, 0.0, 32.0, &hit) == 1 && hit == 1);

    /* jitter suppression: EVICT_FAIL_LIMIT consecutive misses evict the
     * entry, but a hit in between resets the streak */
    Cache cj; cache_init(&cj);
    store(&cj, 9, 100, 0.0, 0.0, 8.0, 1);
    lookup(&cj, 9, 100, 100.0, 0.0, 8.0, &hit);  /* fail 1 */
    check("f1", cj.n == 1 && hit == 0);
    lookup(&cj, 9, 100, 0.0, 0.0, 8.0, &hit);    /* hit: streak resets */
    check("reset", hit == 1);
    lookup(&cj, 9, 100, 100.0, 0.0, 8.0, &hit);  /* fail 1 again */
    lookup(&cj, 9, 100, 100.0, 0.0, 8.0, &hit);  /* fail 2 */
    check("f2", cj.n == 1);
    lookup(&cj, 9, 100, 100.0, 0.0, 8.0, &hit);  /* fail 3: evicted */
    check("evicted", cj.n == 0 && hit == 0);
    check("gone", lookup(&cj, 9, 100, 0.0, 0.0, 8.0, &hit) == 2 && hit == 0);

    /* fixed capacity: the table never evicts on its own, so policy output
     * stays fully deterministic */
    Cache full; cache_init(&full);
    for (int i = 0; i < MAXE; i++)
        store(&full, i, 100, 0.0, 0.0, 8.0, 1);
    check("cap", store(&full, 99, 100, 0.0, 0.0, 8.0, 1) == -2);
    check("bad", lookup(&c, 1, 100, 0.0, 0.0, 0.0, &hit) == -1);

    /* determinism: the same trajectory on two fresh caches gives the same
     * hit sequence, including camera changes and jitter eviction. On a miss
     * the fresh result is stored at the new position, so each later failure
     * is measured from there; the failure streak survives the refresh until a
     * real hit clears it. */
    Query traj[] = {
        { 1, 100,   0.0, 0.0, 8.0, 1 },   /* miss, insert            */
        { 1, 100,   1.0, 0.0, 8.0, 1 },   /* hit: streak cleared     */
        { 1, 100,  20.0, 0.0, 8.0, 1 },   /* miss f1, refresh        */
        { 1, 200,  20.0, 0.0, 8.0, 1 },   /* miss f2 (camera), store */
        { 1, 200,  20.0, 0.0, 8.0, 1 },   /* hit: streak cleared     */
        { 2, 200,   0.0, 0.0, 8.0, 0 },   /* miss, insert id 2       */
        { 1, 200,  90.0, 0.0, 8.0, 1 },   /* miss f1, refresh        */
        { 1, 200, 180.0, 0.0, 8.0, 1 },   /* miss f2                 */
        { 1, 200, 180.0, 0.0, 8.0, 1 },   /* hit: streak cleared     */
        { 1, 200, 270.0, 0.0, 8.0, 1 },   /* miss f1, refresh        */
        { 1, 200, 360.0, 0.0, 8.0, 1 },   /* miss f2                 */
        { 1, 200, 450.0, 0.0, 8.0, 1 },   /* miss f3: id 1 evicted   */
        { 1, 200, 450.0, 0.0, 8.0, 1 },   /* miss: reinserted, fails=0 */
    };
    enum { M = (int)(sizeof(traj) / sizeof(traj[0])) };
    Cache a, b;
    int ha[16], hb[16];
    cache_init(&a); cache_init(&b);
    check("sim", run_trajectory(&a, traj, M, ha) == 0 &&
                 run_trajectory(&b, traj, M, hb) == 0);
    int same = 1;
    for (int i = 0; i < M; i++) if (ha[i] != hb[i]) same = 0;
    check("deterministic", same);
    /* expected sequence: 0100100010001. The in-place hit at k8 clears the
     * streak; k9..k11 are three misses that evict id 1, whose fresh result
     * is reinserted at k11, so the identical query at k12 hits again. */
    check("seq", ha[0] == 0 && ha[1] == 1 && ha[3] == 0 && ha[4] == 1 &&
                 ha[8] == 1 && ha[9] == 0 && ha[10] == 0 &&
                 ha[11] == 0 && ha[12] == 1);
    /* three consecutive misses with no intervening hit evict, then reinsert */
    check("evict_reinsert", a.n == 2 && find(&a, 1) != NULL &&
                            find(&a, 1)->fails == 0);
    check("rate", hit_rate(traj, M) >= 0.0 && hit_rate(traj, M) <= 1.0);

    /* the two tunables, as fractions/counts of one level texel edge */
    printf("pos_texel_fraction=%.2f\n", POS_TEXEL_FRACTION);
    printf("evict_fail_limit=%d\n", EVICT_FAIL_LIMIT);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
