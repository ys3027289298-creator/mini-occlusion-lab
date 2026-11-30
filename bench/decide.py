#!/usr/bin/env python3
"""Derive the two decision numbers from the occ harness.

B*: frame budget (us) where sync and async+sorted really cost the same,
    measured on the full frame-time distribution (median and p95), under
    both latency models. Cross-checked against the budget where the raw
    (unsorted) path's mean per-frame divergence falls to K.

K : per-frame differing-object count attributable to float-order noise --
    the tolerance you can accept without calling a replay "broken".

Usage (from bench/): python3 -I decide.py
Writes ../artifacts/bench/decision.json
"""
import json
import os
import statistics
import struct
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
OCC = os.path.join(HERE, "occ")
ART = os.path.join(HERE, "..", "artifacts", "bench")
MAX_OBJ = 4096
STRIDE = (MAX_OBJ + 7) // 8
FRAMES = 400
HEAVY = 128
JITTER = 4000
SEEDS = (1, 11, 77, 203, 999)
BIG = 10 ** 9


def run(mode, frames=FRAMES, workers=4, heavy=HEAVY, jitter=JITTER,
        budget=BIG, seed=1, forder=0, ulp=0.0, trace=0, dist=0,
        want_bits=False, reps=1):
    metrics = []
    bits = None
    for _ in range(reps):
        with tempfile.TemporaryDirectory() as td:
            bp = os.path.join(td, "b.bin")
            cmd = [OCC, "--mode", mode, "--frames", str(frames),
                   "--workers", str(workers), "--heavy", str(heavy),
                   "--jitter", str(jitter), "--budget", str(budget),
                   "--seed", str(seed), "--forder", str(forder),
                   "--ulp", str(ulp), "--trace", str(trace), "--dist", str(dist),
                   "--bits-out", bp]
            out = subprocess.run(cmd, check=True, capture_output=True,
                                 text=True).stdout
            m = {}
            for line in out.splitlines():
                if "=" in line:
                    k, v = line.split("=", 1)
                    try:
                        m[k] = float(v) if ("." in v or "e" in v.lower()) else int(v)
                    except ValueError:
                        m[k] = v
            metrics.append(m)
            if want_bits:
                bits = open(bp, "rb").read()
    return metrics, bits


def bitmaps(blob, frames=FRAMES):
    return [blob[f * STRIDE:(f + 1) * STRIDE] for f in range(frames)]


def per_frame_diff(a, b, frames=FRAMES):
    return [sum(bin(x ^ y).count("1") for x, y in zip(a[f], b[f]))
            for f in range(frames)]


def med(xs):
    return statistics.median(xs)


def crossings(points, target, key):
    """Linear interpolation of the x where key(x) crosses target."""
    out = []
    for a, b in zip(points, points[1:]):
        va, vb = a[key], b[key]
        if (va - target) * (vb - target) <= 0 and va != vb:
            t = (va - target) / (va - vb)
            out.append(a["x"] + t * (b["x"] - a["x"]))
    return out


def bisect_cross(dist, workers, target, lo, hi, jitter=JITTER, iters=10):
    """Find budget where sorted MAIN_MED_MS == target (median of 3 reps)."""
    for _ in range(iters):
        mid = (lo + hi) // 2
        ms, _ = run("async-sorted", budget=mid, dist=dist, workers=workers,
                    jitter=jitter, seed=11, reps=3)
        v = med([m["MAIN_MED_MS"] for m in ms])
        if v >= target:
            lo = mid
        else:
            hi = mid
        if hi - lo <= 100:
            break
    return (lo + hi) / 2, v


def main():
    d = {}
    # ---------------- sync baseline (the "cost" side) ----------------
    sm, _ = run("sync", reps=7)
    sync_med = med([m["MAIN_MED_MS"] for m in sm])
    sync_p95 = med([m["MAIN_P95_MS"] for m in sm])
    d["sync"] = {"main_med_ms": sync_med, "main_p95_ms": sync_p95}
    _, ref_bits = run("sync", want_bits=True)
    ref = bitmaps(ref_bits)
    d["vis_med"] = med([sum(bin(b).count("1") for b in fr) for fr in ref])

    # ---------------- sorted: cost vs budget, both latency models ----
    grid = [2500, 3000, 3200, 3400, 3500, 3600, 3700, 3800, 3900, 4000,
            4500, 12000, 14000, 15000, 16000, 16500, 17000]
    rows = []
    for B in grid:
        for dist in (0, 1):
            ms, _ = run("async-sorted", budget=B, dist=dist, seed=11, reps=3)
            rows.append({
                "x": B, "dist": dist,
                "main_med_ms": med([m["MAIN_MED_MS"] for m in ms]),
                "main_p95_ms": med([m["MAIN_P95_MS"] for m in ms]),
                "overrun_us": ms[0]["OVERRUN_TOTAL_US"],
            })
    d["sorted_rows"] = rows
    d["cross_cost_median_uniform_us"] = crossings(
        [r for r in rows if r["dist"] == 0], sync_med, "main_med_ms")
    d["cross_cost_p95_uniform_us"] = crossings(
        [r for r in rows if r["dist"] == 0], sync_p95, "main_p95_ms")
    d["cross_cost_median_tail_us"] = crossings(
        [r for r in rows if r["dist"] == 1], sync_med, "main_med_ms")
    d["cross_cost_median_tail_bisect_us"] = bisect_cross(
        1, 4, sync_med, 15000, 17000)
    d["cross_cost_median_uniform_bisect_us"] = bisect_cross(
        0, 4, sync_med, 3400, 3800)

    # ---------------- raw: divergence vs budget ----------------------
    raw = []
    for B in [2500, 3000, 3200, 3400, 3500, 3600, 3700, 3800, 3900, 4000]:
        agg = []
        for sd in SEEDS:
            _, rb = run("async-raw", budget=B, seed=sd, want_bits=True)
            agg.append(per_frame_diff(ref, bitmaps(rb)))
        raw.append({
            "x": B,
            "diff_per_frame": sum(sum(a) for a in agg) / (len(agg) * FRAMES),
            "max_frame_diff": max(max(a) for a in agg),
            "frames_with_any": med([sum(1 for v in a if v) for a in agg]),
        })
    d["raw_rows"] = raw
    d["cross_raw_1obj_us"] = crossings(raw, 1.0, "diff_per_frame")

    # raw path under the long-tail completion model: where does its worst
    # frame fall to the acceptance tolerance K (<= 2 objects)?
    raw_tail = []
    for B in (4000, 10000, 12000, 14000, 16000, 20000):
        agg = []
        for sd in SEEDS:
            _, rb = run("async-raw", budget=B, seed=sd, dist=1, want_bits=True)
            agg.append(per_frame_diff(ref, bitmaps(rb)))
        raw_tail.append({
            "x": B,
            "diff_per_frame": sum(sum(a) for a in agg) / (len(agg) * FRAMES),
            "max_frame_diff": max(max(a) for a in agg),
        })
    d["raw_tail_rows"] = raw_tail
    d["raw_tail_within_K2_us"] = next(
        (r["x"] for r in raw_tail if r["max_frame_diff"] <= 2), None)

    # ---------------- K: float-order noise floor ---------------------
    kcurve = []
    for u in (0.0, 1e-7, 1e-6, 5e-6, 1e-5, 5e-5, 1e-4):
        _, ub = run("sync", ulp=u, want_bits=True)
        pf = per_frame_diff(ref, bitmaps(ub))
        kcurve.append({"ulp": u, "total": sum(pf),
                       "mean_per_frame": sum(pf) / FRAMES,
                       "p95": sorted(pf)[int(FRAMES * 0.95)],
                       "p99": sorted(pf)[int(FRAMES * 0.99)],
                       "max": max(pf),
                       "frames_with_any": sum(1 for v in pf if v)})
    d["k_curve"] = kcurve
    _, fb0 = run("sync", forder=0, want_bits=True)
    _, fb1 = run("sync", forder=1, want_bits=True)
    d["natural_forder_diff"] = sum(per_frame_diff(bitmaps(fb0), bitmaps(fb1)))
    d["near_plane_total"] = sm[0]["NEAR_PLANE_TOTAL"]
    d["near_lod_total"] = sm[0]["NEAR_LOD_TOTAL"]

    # ---------------- sensitivity: jitter / workers ------------------
    sens = []
    for jit in (3000, 4000, 5000):
        for wk in (2, 4, 8):
            cross, _ = bisect_cross(0, wk, sync_med, jit // 2, jit,
                                    jitter=jit, iters=9)
            sens.append({"jitter_us": jit, "workers": wk, "cross_us": cross})
    d["sensitivity"] = sens

    # ---------------- observer effect --------------------------------
    obs = []
    for tr in (0, 1, 2):
        ms, _ = run("sync", trace=tr, reps=5)
        obs.append({"trace": tr,
                    "main_med_ms": med([m["MAIN_MED_MS"] for m in ms]),
                    "records": ms[0]["TRACE_RECORDS"]})
    base = obs[0]["main_med_ms"]
    for o in obs:
        o["slowdown_pct"] = 100.0 * (o["main_med_ms"] - base) / base
    d["observer"] = obs

    print(json.dumps(d, indent=2))
    os.makedirs(ART, exist_ok=True)
    with open(os.path.join(ART, "decision.json"), "w") as fp:
        json.dump(d, fp, indent=2)


if __name__ == "__main__":
    main()
