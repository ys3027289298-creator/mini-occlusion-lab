#!/usr/bin/env python3
"""HZB mip-level count: build-vs-query cost model.

Cost model (normalized to one full-screen texel pass, T0 = W*H):

  Build  B(L) = sum_{k=0}^{L-1} T0/4^k     (2x2 min downsample, one level per
           b(L) = B/T0 = (4/3)(1 - 4^-L)    halving; saturates at 4/3 passes)

  Query  each object has an ideal level L*: the mip whose texel edge is about
         its smallest screen edge. At L >= L* one fixed-size conservative test
         costs the base q0 = 1/T0. If the pyramid stops short, the box covers
         ~4x more texels per missing level; charge a linearized over-tap
         penalty p per missing level:
           q(L) = q0 * (1 + p * max(0, L* - L))
           Q(N,L) = N * q(L)

  Total  C(N,L) = b(L) + (N/T0) * (1 + p * max(0, L* - L))

Structural result (marginal analysis, L < L*):
  * adding level L costs  db = 4^-(L-1)                 (geometric, shrinking 4x)
  * it saves             dQ = (N/T0) * p               (constant per level)
  Level 2 is the expensive step; once it pays, every level through L* pays,
  so the discrete optimum is a corner: L_opt in {1 (base only), L*}.
"""
import json
import math

T0 = 256 * 256            # full-resolution texels, matches hzb.c MAXDIM=256
MAX_L = 9                 # 256 -> 128 -> ... -> 1 is 9 levels
P_DEFAULT = 32            # over-tap cost per missing level (in q0 units)
L_FIXED = 6               # the "fixed middle level" policy
L_PRACTICAL = 3           # engineering floor: never ship a bare base buffer

# (label, object count, smallest projected edge in pixels -> ideal level L*)
# texel edge at mip index k is 2^k px; L* = k+1 levels built reaches that mip.
TIERS = [
    ("sparse", 100, 64),       # big far-occluder-like objects, few of them
    ("medium", 2000, 16),
    ("dense", 100_000, 4),     # many small objects
]


def build_cost_norm(L):
    """Total pyramid texels with L levels, divided by T0."""
    return (4.0 / 3.0) * (1.0 - 4.0 ** (-L))


def ideal_level(edge_px):
    """Mip count whose top texel edge is approximately the object's min edge."""
    return int(round(math.log2(edge_px))) + 1


def query_norm(N, L, L_star, p):
    return (N / T0) * (1.0 + p * max(0, L_star - L))


def total_cost(N, L, L_star, p):
    return build_cost_norm(L) + query_norm(N, L, L_star, p)


def sweep(N, L_star, p):
    rows = []
    for L in range(1, MAX_L + 1):
        b = build_cost_norm(L)
        q = query_norm(N, L, L_star, p)
        rows.append({"L": L, "build": b, "query": q, "total": b + q})
    return rows


def main():
    report = {"T0": T0, "p": P_DEFAULT, "L_fixed": L_FIXED,
              "L_practical": L_PRACTICAL, "tiers": []}
    print(f"T0={T0} texels, p={P_DEFAULT}, fixed L={L_FIXED}\n")

    # pure inverse-L continuous model: C = b(L) + alpha/L, b -> 4/3.
    # interior stationary point is a MAXIMUM (C'' < 0 there); minima are at
    # the boundaries. L=1 wins iff C(1)=1+alpha < C(inf)=4/3, i.e. alpha > 1/3.
    print("continuous inverse model boundary rule: deep pyramid wins iff "
          "N/T0 > 1/3 = 0.333\n")

    for label, N, edge in TIERS:
        L_star = ideal_level(edge)
        rows = sweep(N, L_star, P_DEFAULT)
        opt = min(rows, key=lambda r: r["total"])
        fixed = next(r for r in rows if r["L"] == L_FIXED)
        practical = next(r for r in rows if r["L"] == L_PRACTICAL)
        overhead = (fixed["total"] - opt["total"]) / opt["total"] * 100.0
        alpha = N / T0

        # marginal threshold: level 2 (the priciest) pays iff N > T0/(4p)
        n_threshold = T0 / (4 * P_DEFAULT)

        # sensitivity to the over-tap penalty p
        sens = []
        for p in (16, 32, 64):
            rs = sweep(N, L_star, p)
            o = min(rs, key=lambda r: r["total"])
            f_total = build_cost_norm(L_FIXED) + query_norm(N, L_FIXED, L_star, p)
            sens.append({
                "p": p,
                "L_opt": o["L"],
                "C_opt": o["total"],
                "C_fixed": f_total,
                "overhead_pct": (f_total - o["total"]) / o["total"] * 100.0,
            })

        tier = {
            "label": label, "N": N, "min_edge_px": edge, "L_star": L_star,
            "alpha": alpha,
            "sweep": rows,
            "L_opt": opt["L"], "C_opt": opt["total"],
            "build_at_opt": opt["build"], "query_at_opt": opt["query"],
            "C_fixed": fixed["total"],
            "build_at_fixed": fixed["build"], "query_at_fixed": fixed["query"],
            "overhead_pct": overhead,
            "C_practical_floor": practical["total"],
            "practical_vs_opt_pct":
                (practical["total"] - opt["total"]) / opt["total"] * 100.0,
            "level2_threshold_N": n_threshold,
            "sensitivity": sens,
        }
        report["tiers"].append(tier)

        print(f"== {label:6s} N={N:>7d}  min_edge={edge:>3d}px  L*={L_star}  "
              f"alpha=N/T0={alpha:.5f}")
        print(f"{'L':>2} {'build':>9} {'query':>10} {'total':>10}")
        for r in rows:
            mark = ""
            if r["L"] == opt["L"]:
                mark = "  <- optimum"
            elif r["L"] == L_FIXED:
                mark = "  <- fixed"
            print(f"{r['L']:>2} {r['build']:>9.5f} {r['query']:>10.5f} "
                  f"{r['total']:>10.5f}{mark}")
        print(f"optimum L={opt['L']}  C*={opt['total']:.5f} "
              f"(build {opt['build']:.5f} / query {opt['query']:.5f})")
        print(f"fixed   L={L_FIXED}  C ={fixed['total']:.5f}  "
              f"extra={overhead:+.1f}%  (abs +{fixed['total']-opt['total']:.5f})")
        print(f"practical floor L={L_PRACTICAL}: C={practical['total']:.5f}, "
              f"vs optimum {tier['practical_vs_opt_pct']:+.1f}%")
        print(f"level-2 marginal threshold N > {n_threshold:.0f}; "
              f"sensitivity: "
              + ", ".join(f"p={s['p']}:Lopt={s['L_opt']},oh={s['overhead_pct']:.1f}%"
                          for s in sens))
        print()

    with open("hzb_levels_data.json", "w") as f:
        json.dump(report, f, indent=2)
    print("wrote hzb_levels_data.json")


if __name__ == "__main__":
    main()
