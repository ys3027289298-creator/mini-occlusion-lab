
/* cullcost microbenchmarks: calibrate the three unit costs on this machine.
   These are CPU-side proxies for GPU costs -- the structural results do not
   depend on them, and every coefficient can be overridden via env vars:
     CULLCOST_Q_NS, CULLCOST_DC_NS, CULLCOST_TRI_NS  (nanoseconds per unit).  */
#include "core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* query: HZB-like dependent loads with a max reduction, matching the access
   pattern in hzb_query_cull (rect walk + compare + accumulate). */
double bench_query_per_texel_ns(void) {
    enum { ITERS = 200000, RECT = 64 };
    static float buf[RECT * RECT + 64];
    for (int i = 0; i < RECT * RECT; i++) buf[i] = (float)(i * 2654435761u);
    double t0 = now_sec();
    volatile float sink = 0.0f;
    float acc = 0.0f;
    for (int it = 0; it < ITERS; it++) {
        int base = (it * 7) % (RECT * RECT / 2);
        float m = -1e30f;
        for (int k = 0; k < RECT; k++) {
            float v = buf[base + k];
            if (v > m) m = v;
        }
        acc += m;
    }
    sink = acc;
    double dt = now_sec() - t0;
    (void)sink;
    return dt * 1e9 / ((double)ITERS * RECT);
}

/* draw call: per-call driver overhead.  A real driver call cannot run on this
   box, so we use the closest CPU-visible proxy -- an indirect call through a
   function pointer plus argument marshalling, repeated in a batch. */
static float dc_payload(float a, float b, float c, int tag) {
    float r = a + b * 0.5f + c * 0.25f;
    if (tag & 1) r = -r;
    return r;
}
typedef float (*dc_fn)(float, float, float, int);
double bench_dc_per_call_ns(void) {
    enum { ITERS = 2000000 };
    static dc_fn fptrs[16];
    for (int i = 0; i < 16; i++) fptrs[i] = dc_payload;
    double t0 = now_sec();
    volatile float sink = 0.0f;
    float acc = 0.0f;
    for (int it = 0; it < ITERS; it++)
        acc += fptrs[it & 15](1.0f, 2.0f, 3.0f, it);
    sink = acc;
    double dt = now_sec() - t0;
    (void)sink;
    return dt * 1e9 / ITERS;
}

/* triangle work: per-triangle vertex-ish arithmetic (transform + shade-ish). */
double bench_tri_per_tri_ns(void) {
    enum { ITERS = 200000, TRIS = 1024 };
    double t0 = now_sec();
    volatile float sink = 0.0f;
    float acc = 0.0f;
    for (int it = 0; it < ITERS; it++) {
        float s = 0.0f;
        float v = (float)it * 0.001f;
        for (int k = 0; k < TRIS; k++) {
            float x = v + (float)k;
            s += sqrtf(x * 0.0001f + 1.0f) * 0.75f
               + fabsf(sinf(x * 0.01f)) * 0.25f;
        }
        acc += s;
    }
    sink = acc;
    double dt = now_sec() - t0;
    (void)sink;
    return dt * 1e9 / ((double)ITERS * TRIS);
}

double override_or_measured(const char* name, double measured) {
    const char* env = getenv(name);
    if (env && *env) {
        double v = atof(env);
        if (v > 0.0) return v;
    }
    return measured;
}
