
/* cullcost: measure the culling-strength interval where extra culling is a net
   loss.  Three cost channels, matching the three mechanisms:
     1. batch breakup  -- partial culling splits merged draw calls (dc cost)
     2. state switches -- shared state groups are entered regardless, saving = 0
     3. query cost     -- finer HZB levels touch 4x texels per level (q cost)
   The triangle savings of successful culls are the benefit term. */
#ifndef CULLCOST_CORE_H
#define CULLCOST_CORE_H

#include <stdint.h>

#define SIDE 256                 /* depth buffer is SIDE x SIDE            */
#define MAX_LEVELS 9             /* 256 -> 128 -> ... -> 1, 9 levels       */
#define N_OBJ 2048
#define BATCH_K 8                /* objects per merged batch               */
#define N_BATCH (N_OBJ / BATCH_K)
#define OBJ_PER_GROUP 64        /* objects sharing one render-state group */
#define N_GROUP (N_OBJ / OBJ_PER_GROUP)
#define LEVEL0_TRI 8            /* triangles per object (small-object regime) */
#define TRI_ENV "CULLCOST_TRIS_PER_OBJ" /* env override name */

typedef struct {
    int x0, y0, x1, y1;         /* screen rect of the object's box        */
    float min_depth;            /* nearest depth of the box               */
    int batch;                  /* merged-draw-call group, 0..N_BATCH-1   */
    int state_group;            /* shared render state, 0..N_GROUP-1      */
    int first_cull_level;       /* first HZB level that culls it, or -1   */
} Obj;

typedef struct {
    int level;
    int culled;                 /* objects culled at this level           */
    int broken_batches;         /* batches partially culled               */
    int dc_delta;               /* draw-call delta vs zero-cull baseline  */
    int groups_surviving;       /* state groups still entered              */
    long long texels;           /* total HZB texels read by all queries   */
} LevelStat;

/* deterministic scene + depth buffer (max-pyramid HZB) */
void scene_build(Obj* objs, float* depth, unsigned seed);
int hzb_build_max(const float* src, float* levels, int* offsets);
/* conservative query: cull (return 1) when box nearest depth is farther than
   the maximum stored depth over every texel its rect covers at this level.
   *reads receives the number of texels touched. */
int hzb_query_cull(const float* levels, const int* offsets, int level,
                   int x0, int y0, int x1, int y1, float min_depth,
                   long long* reads);

void sweep_realistic(const Obj* objs_in, const float* levels,
                     const int* offsets, LevelStat* stats, Obj* objs_work);
void sweep_mergelocked(const Obj* objs_in, const float* levels,
                       const int* offsets, LevelStat* stats);

/* left endpoint: inferred from batch structure only, no timing data.
   returns the level, writes the cull fraction at that level. */
int infer_left_endpoint(const Obj* objs, const LevelStat* stats,
                        double* cull_frac_out, int* breaking_batch_out);

/* microbenchmarks: nanoseconds per unit of work */
double bench_query_per_texel_ns(void);
double bench_dc_per_call_ns(void);
double bench_tri_per_tri_ns(void);

/* timing helper, returns elapsed wall time in seconds */
double now_sec(void);

#endif
