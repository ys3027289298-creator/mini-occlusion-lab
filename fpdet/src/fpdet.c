
/* fpdet: 证明跨平台可见集差异是否由浮点求值差异引起。

   对同一份 box_vs_plane, 用三条互相独立的求值路径跑逐位相同的输入:
     PATH_FLOAT  严格 binary32, 每步舍入, 禁止融合 (x86-64 SSE 默认)
     PATH_FMA    每个 a*b+c 融合一次舍入 (ARM64 默认 / gcc -mfma -fp-contract=fast)
     PATH_DOUBLE binary64 累加, 比较前转回 float
   输入位完全相同, 只有求值路径不同。

   做法: 用种子化几何生成 300 个场景, 对每个场景把 p.d 解到精确边界
   (float64 下 d + r == 0) 再绕着它扫 +/-4000 个连续 float。落在哪一侧由
   三角形的符号决定, 所以扫描中心是真正的最坏情形位置。统计:
     - 有多少场景的两条路径在带内给出不同判定
     - 实测翻转带宽(以 p.d 的 ulp 计)与误差界 2*gamma_k*S 的比值
     - 带外(距带边 >=1 步)是否始终一致

   误差界: 一次浮点求值的绝对误差 <= gamma_k * S, gamma_k = k*u/(1-k*u),
   u = 2^-24, k 为舍入次数, S 为所有 |项| 之和 (Higham 2002, 式 3.1)。
   两条路径各偏一侧时最大差为 2*gamma_k*S, 故带外必然一致。 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdint.h>

typedef struct { float nx, ny, nz, d; } Plane;
typedef struct { float cx, cy, cz, hx, hy, hz; } Box;

enum { PATH_FLOAT = 0, PATH_FMA = 1, PATH_DOUBLE = 2 };

static uint32_t fbits(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static float from_bits(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }

/* 三条求值路径。volatile 落点防止编译器把 PATH_FLOAT 也融合掉。 */
static int classify(const Plane* p, const Box* b, int path) {
    float d, r;
    if (path == PATH_FLOAT) {
        volatile float t0 = p->nx * b->cx;
        volatile float t1 = p->ny * b->cy;
        volatile float t2 = p->nz * b->cz;
        volatile float s0 = t0 + t1;
        volatile float s1 = s0 + t2;
        d = s1 + p->d;
        volatile float u0 = fabsf(p->nx) * b->hx;
        volatile float u1 = fabsf(p->ny) * b->hy;
        volatile float u2 = fabsf(p->nz) * b->hz;
        volatile float v0 = u0 + u1;
        r = v0 + u2;
    } else if (path == PATH_FMA) {
        d = fmaf(p->nz, b->cz, fmaf(p->ny, b->cy, p->nx * b->cx)) + p->d;
        r = fmaf(fabsf(p->nz), b->hz, fmaf(fabsf(p->ny), b->hy, fabsf(p->nx) * b->hx));
    } else {
        double dn = p->nx, dny = p->ny, dnz = p->nz;
        double dd = dn * b->cx + dny * b->cy + dnz * b->cz + (double)p->d;
        double dr = fabs(dn) * b->hx + fabs(dny) * b->hy + fabs(dnz) * b->hz;
        d = (float)dd; r = (float)dr;
    }
    if (d + r < 0.0f) return 0;       /* 完全在外 */
    if (d - r > 0.0f) return 2;       /* 完全在内 */
    return 1;                          /* 相交 */
}

/* 与路径无关的上界: S 用 double 算, 避免上界本身被求值方式影响 */
static double error_bound(const Plane* p, const Box* b, int k) {
    volatile double S = fabs((double)p->nx) * fabs((double)b->cx)
                      + fabs((double)p->ny) * fabs((double)b->cy)
                      + fabs((double)p->nz) * fabs((double)b->cz)
                      + fabs((double)p->d)
                      + fabs((double)p->nx) * b->hx
                      + fabs((double)p->ny) * b->hy
                      + fabs((double)p->nz) * b->hz;
    const double u = 0x1p-24;
    const double g = (double)k * u / (1.0 - (double)k * u);
    return g * S;
}

static uint32_t lcg(uint32_t* s) { *s = *s * 1664525u + 1013904223u; return *s; }
static float rndf(uint32_t* s, float lo, float hi) {
    uint32_t u = lcg(s) >> 8;
    return lo + (hi - lo) * ((float)u / 16777216.0f);
}

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

typedef struct { int first, last, count; } Band;

static Band scan_band(Plane p, const Box* b, int pa, int pb, int half) {
    Band band = { 0, 0, 0 };
    uint32_t c = fbits(p.d);
    for (int i = -half; i <= half; i++) {
        Plane q = p;
        q.d = from_bits((uint32_t)((int64_t)c + i));
        if (classify(&q, b, pa) != classify(&q, b, pb)) {
            if (band.count == 0) band.first = i;
            band.last = i;
            band.count++;
        }
    }
    return band;
}

int main(void) {
    const int SCENES = 300, HALF = 4000;
    int scenes_fma = 0, scenes_dbl = 0, outside_bad = 0;
    double ratio_fma_max = 0.0, ratio_dbl_max = 0.0;
    double width_fma_max = 0.0;
    int width_fma_median_steps[SCENES]; int nw = 0;

    for (int scene = 0; scene < SCENES; scene++) {
        uint32_t s = (uint32_t)(12345 + scene * 7919);
        Plane p;
        p.nx = rndf(&s, -1.0f, 1.0f);
        p.ny = rndf(&s, -1.0f, 1.0f);
        p.nz = rndf(&s, -1.0f, 1.0f);
        float len = sqrtf(p.nx * p.nx + p.ny * p.ny + p.nz * p.nz);
        p.nx /= len; p.ny /= len; p.nz /= len;
        Box b;
        b.cx = rndf(&s, -900.0f, 900.0f);
        b.cy = rndf(&s, -900.0f, 900.0f);
        b.cz = rndf(&s, -900.0f, 900.0f);
        b.hx = rndf(&s, 0.1f, 300.0f);
        b.hy = rndf(&s, 0.1f, 300.0f);
        b.hz = rndf(&s, 0.1f, 300.0f);

        /* 把精确决策边界放在 p.d 上 */
        double dot = (double)p.nx * b.cx + (double)p.ny * b.cy + (double)p.nz * b.cz;
        double r   = fabs((double)p.nx) * b.hx + fabs((double)p.ny) * b.hy + fabs((double)p.nz) * b.hz;
        p.d = (float)(-(dot + r));

        Band bf = scan_band(p, &b, PATH_FLOAT, PATH_FMA, HALF);
        Band bd = scan_band(p, &b, PATH_FLOAT, PATH_DOUBLE, HALF);
        if (bf.count > 0) scenes_fma++;
        if (bd.count > 0) scenes_dbl++;

        double bound = 2.0 * error_bound(&p, &b, 6);
        float ulp = nextafterf(p.d, p.d + 1e6f) - p.d;
        if (bf.count > 0) {
            double w = (double)(bf.last - bf.first + 1) * ulp;
            if (w / bound > ratio_fma_max) ratio_fma_max = w / bound;
            if (w > width_fma_max) width_fma_max = w;
            if (nw < SCENES) width_fma_median_steps[nw++] = bf.last - bf.first + 1;
        }
        if (bd.count > 0) {
            double w = (double)(bd.last - bd.first + 1) * ulp;
            if (w / bound > ratio_dbl_max) ratio_dbl_max = w / bound;
        }

        /* 带外采样: 距带边 1..64 步, 两侧各取, 必须一致 */
        if (bf.count > 0) {
            uint32_t c = fbits(p.d);
            for (int i = 1; i <= 64; i++) {
                int offs[2] = { bf.first - i, bf.last + i };
                for (int t = 0; t < 2; t++) {
                    Plane q = p;
                    q.d = from_bits((uint32_t)((int64_t)c + offs[t]));
                    if (classify(&q, &b, PATH_FLOAT) != classify(&q, &b, PATH_FMA)) outside_bad++;
                }
            }
        }
    }

    /* 排序求中位数(简单插入排序, 场景数小) */
    for (int i = 1; i < nw; i++) {
        int v = width_fma_median_steps[i], j = i - 1;
        while (j >= 0 && width_fma_median_steps[j] > v) {
            width_fma_median_steps[j + 1] = width_fma_median_steps[j]; j--;
        }
        width_fma_median_steps[j + 1] = v;
    }
    int med = nw > 0 ? width_fma_median_steps[nw / 2] : 0;

    check("float_vs_fma_differs", scenes_fma > 0);
    check("float_vs_double_differs", scenes_dbl > 0);
    check("outside_band_agrees", outside_bad == 0);
    check("observed_band_within_bound", ratio_fma_max <= 1.0);

    printf("scenes=%d\n", SCENES);
    printf("scenes_differing_float_vs_fma=%d\n", scenes_fma);
    printf("scenes_differing_float_vs_double=%d\n", scenes_dbl);
    printf("band_width_steps_median=%d\n", med);
    printf("band_width_max_abs=%.6g\n", width_fma_max);
    printf("max_band_over_bound_float_vs_fma=%.3f\n", ratio_fma_max);
    printf("max_band_over_bound_float_vs_double=%.3f\n", ratio_dbl_max);
    printf("outside_band_mismatches=%d\n", outside_bad);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
