/* adaptive.h: one culling policy, aggressiveness as a continuous scalar.
 *
 * The scalar s in [0,1] is the only thing that differs between an indoor
 * corridor and an open plain. It is measured per frame from two scene
 * features -- never from a scene label. Everything downstream of s is
 * monotone: margin, query level, and whether HZB occlusion runs at all.
 */
#ifndef ADAPTIVE_H
#define ADAPTIVE_H

/* design constants: the three-segment map's breakpoints and endpoints.
 *
 * The four feature endpoints are not hand-picked. They are solved from the
 * two calibration landings (first 60 frames of each trace), at the outer
 * percentile of each class:
 *
 *   A_PHI_0 <- plain    phi p95   (this side must already be fully 0)
 *   A_PHI_1 <- corridor phi p5    (this side must already be fully 1)
 *   A_M_1   <- corridor m   p95   (this side must already be fully 0)
 *   A_M_0   <- plain    m   p5    (this side must already be fully 1)
 *
 * Units: phi is a screen-area fraction; m is metres per frame of camera
 * travel, which is why its endpoints are ~0.03 (corridor creep) and ~0.6
 * (plain drive), not screen pixels.
 *
 * Anything in between is the only interpolation region, so the map is a
 * statement about the two measured scenes, not a guess.
 */
#define A_PHI_0   0.0125f /* occlusion fraction: below this e_phi = 0      */
#define A_PHI_1   0.3823f /* occlusion fraction: above this e_phi = 1      */
#define A_M_0     0.600f  /* m/frame: below this e_m = 1                   */
#define A_M_1     0.030f  /* m/frame: above this e_m = 0  (M_1 < M_0)      */
#define A_S_OCC  0.25f    /* s below this: no occlusion query at all       */
#define A_S_FULL 0.75f    /* s above this: finest pyramid level            */

#define A_MARGIN_MAX      2.0f   /* world units, conservative end           */
#define A_MARGIN_MIN      0.15f  /* world units, aggressive end             */
#define A_LEVEL_COARSE    3      /* pyramid level at the conservative end   */
#define A_LEVEL_FINE      0      /* pyramid level at the aggressive end     */

typedef struct {
    float phi;    /* fraction of screen covered by large near occluders */
    float m;      /* mean per-frame displacement of objects, m/frame  */
} SceneFeatures;

typedef struct {
    float s;         /* aggressiveness, clamped to [0,1]                  */
    float e_phi;     /* fragment of the two features, both in [0,1]       */
    float e_m;
    float margin;    /* world-unit safety margin, [0.15, 2.0]             */
    int   level;     /* HZB pyramid level to query, 3 coarse .. 0 fine    */
    int   occlusion; /* 1 = run HZB occlusion, 0 = distance cull only     */
} CullPolicy;

/* the two per-feature maps and their product */
float ad_e_phi(float phi);
float ad_e_m(float m);
float ad_aggression(const SceneFeatures* f);

/* The whole policy from one measurement. cull_policy treats a NULL or NaN
 * feature as the conservative end, so a bad measurement never buys an
 * aggressive policy. */
int   cull_policy(const SceneFeatures* f, CullPolicy* out);

/* convenience: the policy for a single box, given the nearest depth of
 * anything inside its screen rect and the distance the distance-cull uses. */
float cull_test_depth(const CullPolicy* p, float min_scene_depth);
int   cull_should_query(const CullPolicy* p, float box_depth, float distance_cut);
int   cull_is_occluded(const CullPolicy* p, float box_depth, float box_min_depth,
                       float distance_cut);

/* a single frame of scene data, enough to measure both features */
#define CULL_MAX_OBJ 64
typedef struct {
    float screen_w, screen_h;
    float occluder_area;              /* union screen area of occluders, px^2 */
    int   n_obj;
    /* same objects, same order, this frame and last. The displacement is
     * measured in world space, because the feature that matters is how far
     * the scene moved, not how far that motion happens to project -- a
     * distant outdoor object at 60 m/s barely moves on screen, and reading
     * its screen delta would call a fast plain static. */
    float obj_x[CULL_MAX_OBJ];
    float obj_y[CULL_MAX_OBJ];
    float obj_z[CULL_MAX_OBJ];
    float obj_x_prev[CULL_MAX_OBJ];
    float obj_y_prev[CULL_MAX_OBJ];
    float obj_z_prev[CULL_MAX_OBJ];
    char  obj_valid[CULL_MAX_OBJ];    /* 0 = no previous position this frame */
    float fov_y_rad;
} FrameStats;

/* fills *out with phi and m. Returns 0, or <0 on a malformed frame. */
int cull_measure(const FrameStats* fr, SceneFeatures* out);

#endif
