
/* replay.c: run two synthetic scene traces through the real measure + policy
 * code and dump per-frame features and outputs as CSV.
 *
 * The traces are deliberately simple: fixed world objects, a camera that
 * advances and pans. Nothing here "knows" whether it is a corridor or a
 * plain except the numbers it is given; the two scenes differ in occluder
 * spacing/size and in camera speed, which is exactly what a real build would
 * differ in. The CSV is what the verification plot consumes, so the points
 * on the plane are measurements from this module, not a second model.
 *
 * usage: replay > data/scenes.csv
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "adaptive.h"

#define NF 120
#define NOBJ 28
#define NOC 32

typedef struct {
    float speed;       /* m/frame forward                                   */
    float lat;         /* object lateral spread, m                          */
    float zmin, zmax;  /* object depth range                                */
    int   noc;
    float occl_spacing, occl_z0;   /* evenly spaced occluders              */
    float occl_w, occl_h;          /* world size                            */
    float wall_frac;               /* static surface filling the view: the
                                      corridor walls/ceiling; ~0 on an open
                                      plain, where the ground does not
                                      occlude upright objects              */
    unsigned seed;
} Scene;

static float frand(unsigned* s) {
    *s = *s * 1664525u + 1013904223u;
    return (float)(*s >> 8) / 16777216.0f;
}

/* simulate one scene, print one CSV row per frame */
static int run(const char* name, const Scene* sc, int print_header) {
    const float W = 1920.0f, H = 1080.0f, FOV = 1.0f;
    float ox[NOBJ], oz[NOBJ], oh[NOBJ];
    int spawned[NOBJ];      /* frame in which this slot last respawned */
    unsigned rng = sc->seed;
    /* depth of the field: long enough that the camera never drives out of
     * the objects over the trace, which is true of both a corridor you walk
     * down and a plain you drive across. */
    float field = sc->zmin + (sc->zmax - sc->zmin) * 3.0f;
    for (int i = 0; i < NOBJ; i++) {
        ox[i] = (frand(&rng) - 0.5f) * sc->lat;
        oz[i] = sc->zmin + frand(&rng) * (field - sc->zmin);
        oh[i] = 0.4f + frand(&rng) * 1.2f;
        spawned[i] = -1000;
    }
    if (print_header)
        printf("frame,scenario,phi,m,s,margin,level,occlusion\n");

    float camx = 0.0f, camz = 0.0f;
    for (int f = 0; f < NF; f++) {
        camz += sc->speed;
        camx += (frand(&rng) - 0.5f) * 0.02f;
        float camz_prev = camz - sc->speed;

        /* the field is a conveyor: an object the camera has passed is
         * re-placed far ahead, so both scenes keep a full population for the
         * whole trace instead of draining to an empty screen. The slot's
         * previous position is then invalid, which cull_measure must not
         * read as zero motion; such objects are skipped for one frame. */
        for (int i = 0; i < NOBJ; i++) {
            if (oz[i] - camz < 1.5f) {
                ox[i] = (frand(&rng) - 0.5f) * sc->lat;
                oz[i] = camz + field * (0.75f + 0.25f * frand(&rng));
                spawned[i] = f;
            }
        }

        FrameStats st;
        memset(&st, 0, sizeof(st));
        st.screen_w = W; st.screen_h = H; st.fov_y_rad = FOV;

        float total = 0.0f;
        int n = 0;
        for (int i = 0; i < NOBJ; i++) {
            /* world position of the object on screen this frame; the
             * camera is the origin of view space, so subtract its pose */
            float wx = ox[i], wz = oz[i];
            if (wz - camz < 1.5f) continue;       /* passed the camera */
            if (n >= CULL_MAX_OBJ) break;
            st.obj_x[n] = wx; st.obj_y[n] = oh[i]; st.obj_z[n] = wz;
            /* The objects stand still in the world; it is the camera that
             * moves, so the per-frame displacement of an object relative
             * to the moving camera is the camera's own step. Store the
             * object's position as seen from this frame's camera and from
             * last frame's camera, and the difference comes out in metres
             * of camera travel -- which is the feature the policy wants. */
            st.obj_x_prev[n] = wx;
            st.obj_y_prev[n] = oh[i];
            st.obj_z_prev[n] = wz + (camz - camz_prev);
            /* a respawned slot has no prior position */
            st.obj_valid[n] = (spawned[i] != f);
            n++;
        }
        st.n_obj = n;

        /* large occluders: their projected area shrinks as the camera
         * closes on them, so phi rises while the camera is inside the
         * corridor and stays low on the plain where they sit far out. */
        float focal = H / (2.0f * tanf(FOV * 0.5f));
        float screen = W * H;
        int noc = sc->noc > NOC ? NOC : sc->noc;
        /* union coverage, not a plain sum: summing overlapping quads can
         * exceed the screen and pins phi at 1.0, which would hide the very
         * separation this trace is supposed to test. 1 - prod(1 - a_i/A) is
         * the union for independent placement and stays below 1. */
        float open = 1.0f - sc->wall_frac;
        for (int i = 0; i < noc; i++) {
            /* occluders repeat along the path on a fixed spacing, so the
             * camera always sees the same kind of foreground */
            float z = sc->occl_z0 + sc->occl_spacing * (float)i - camz;
            if (z < 0.8f) {
                z += sc->occl_spacing * (float)(noc);  /* the next one ahead */
            }
            float a = (focal * sc->occl_w / z) * (focal * sc->occl_h / z) / screen;
            if (a > 1.0f) a = 1.0f;
            open *= (1.0f - a);
        }
        total = (1.0f - open) * screen;
        st.occluder_area = total;

        SceneFeatures feat;
        CullPolicy pol;
        if (cull_measure(&st, &feat) != 0 || cull_policy(&feat, &pol) != 0) {
            fprintf(stderr, "frame %d failed\n", f);
            return 1;
        }
        printf("%d,%s,%.5f,%.3f,%.5f,%.4f,%d,%d\n",
               f, name, feat.phi, feat.m, pol.s, pol.margin, pol.level, pol.occlusion);
    }
    return 0;
}

int main(void) {
    /* corridor: pillars every 4 m, slow creep, slow pan, narrow lane */
    Scene corridor;
    memset(&corridor, 0, sizeof(corridor));
    corridor.speed = 0.03f;
    corridor.lat = 2.5f;
    corridor.zmin = 3.0f; corridor.zmax = 34.0f;
    corridor.noc = 12;
    corridor.occl_spacing = 4.0f; corridor.occl_z0 = 2.0f;
    corridor.occl_w = 1.4f; corridor.occl_h = 2.4f;
    corridor.wall_frac = 0.30f;
    corridor.seed = 0xC0FFEEu;

    /* plain: scattered far rocks, fast drive, wide field, distant ridge */
    Scene plain;
    memset(&plain, 0, sizeof(plain));
    plain.speed = 0.60f;
    plain.lat = 36.0f;
    plain.zmin = 28.0f; plain.zmax = 62.0f;
    plain.noc = 8;
    plain.occl_spacing = 55.0f; plain.occl_z0 = 600.0f;
    plain.occl_w = 80.0f; plain.occl_h = 22.0f;
    plain.wall_frac = 0.0f;    /* ground does not occlude upright objects */
    plain.seed = 0xBEEFu;

    if (run("corridor", &corridor, 1)) return 1;
    if (run("plain", &plain, 0)) return 1;
    return 0;
}
