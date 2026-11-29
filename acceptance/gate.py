#!/usr/bin/env python3
"""Occlusion-culling acceptance gate.

Implements the three criteria in occlusion-acceptance.md:

  A: p99(q_t) <= Q_ms and max(q_t) <= 3 * Q_ms
  B: p95(q_t / (frame_t - d_t)) * 100 <= R_pct, over GPU-bound frames
  C: for each occlusion-strength layer L, p99(LDR_t^L) <= LDR_L,
     with per-layer sample-count guards.

Measurement guards (invalid => exit 2, rerun; never classified pass/fail):
  - capped frames (frame_t within CAP_EPS_MS of vblank) must be < 20%
  - frames with frame_t - d_t <= 0 must be < 20%
  - each layer's effective frames (n_occ >= 100) must be >= 50%
  - threshold config must satisfy LDR_L1 >= LDR_L2 >= LDR_L3

Input: one or more per-frame CSVs with header

  frame_idx,frame_t,q_t,d_t,ldr_l1,ldr_l2,ldr_l3,n_occ_l1,n_occ_l2,n_occ_l3

Times are milliseconds. Multiple CSVs are concatenated (repeat runs merged,
as the spec requires for quantiles). Missing ldr_* is allowed when the
corresponding n_occ_* is 0.

Exit codes: 0 PASS, 1 FAIL, 2 INVALID.
"""

import argparse
import csv
import math
import sys

COLUMNS = ("frame_idx", "frame_t", "q_t", "d_t",
           "ldr_l1", "ldr_l2", "ldr_l3",
           "n_occ_l1", "n_occ_l2", "n_occ_l3")
LAYERS = ("l1", "l2", "l3")

MIN_OCC_PER_FRAME = 100       # effective-frame threshold for criterion C
MIN_EFFECTIVE_FRAC = 0.50     # per-layer effective frames / all frames
MAX_CAPPED_FRAC = 0.20        # criterion B validity guard
MAX_BAD_DEN_FRAC = 0.20       # criterion B validity guard (frame_t - d_t <= 0)
CAP_EPS_MS = 0.5              # "frame_t within 0.5 ms of vblank" => capped


class RowError(Exception):
    pass


def num(row, key, line, allow_empty=False):
    raw = (row.get(key) or "").strip()
    if raw == "":
        if allow_empty:
            return None
        raise RowError("line %d: empty field %r" % (line, key))
    try:
        v = float(raw)
    except ValueError:
        raise RowError("line %d: field %r is not a number: %r" % (line, key, raw))
    if math.isnan(v) or math.isinf(v):
        raise RowError("line %d: field %r is not finite" % (line, key))
    return v


def load(paths):
    rows = []
    for path in paths:
        with open(path, newline="", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            missing = [c for c in COLUMNS if c not in (reader.fieldnames or [])]
            if missing:
                raise RowError("%s: missing columns: %s" % (path, ", ".join(missing)))
            for line, raw in enumerate(reader, start=2):
                r = {}
                for key in ("frame_t", "q_t", "d_t"):
                    r[key] = num(raw, key, line)
                for key in ("frame_t", "q_t", "d_t"):
                    if r[key] < 0:
                        raise RowError("%s line %d: %s is negative" % (path, line, key))
                for layer in LAYERS:
                    n = num(raw, "n_occ_" + layer, line)
                    if n < 0 or n != int(n):
                        raise RowError("%s line %d: n_occ_%s must be a non-negative integer"
                                       % (path, line, layer))
                    r["n_occ_" + layer] = int(n)
                    ldr = num(raw, "ldr_" + layer, line, allow_empty=(n == 0))
                    if n == 0:
                        ldr = None
                    elif ldr is None:
                        raise RowError("%s line %d: n_occ_%s > 0 but ldr_%s is empty"
                                       % (path, line, layer, layer))
                    elif not (0.0 <= ldr <= 1.0):
                        raise RowError("%s line %d: ldr_%s out of [0,1]: %r"
                                       % (path, line, layer, ldr))
                    r["ldr_" + layer] = ldr
                rows.append(r)
    if not rows:
        raise RowError("no data rows")
    return rows


def quantile_nearest_rank(values, p):
    """Nearest-rank quantile: the ceil(p*n)-th smallest value. Deterministic."""
    if not values:
        return None
    xs = sorted(values)
    n = len(xs)
    k = max(1, min(n, int(math.ceil(p * n))))
    return xs[k - 1]


def pct(v):
    return "n/a" if v is None else "%.4g" % v


def check_measurement(rows, vblank_ms):
    """Return (ok, messages). Invalid measurement means INVALID, not PASS/FAIL."""
    msgs = []
    ok = True

    n = len(rows)
    bad_den = 0
    capped = 0
    for r in rows:
        den = r["frame_t"] - r["d_t"]
        if den <= 0.0:
            bad_den += 1
        if abs(r["frame_t"] - vblank_ms) < CAP_EPS_MS:
            capped += 1
    bad_den_frac = bad_den / n
    msgs.append("B: frames with frame_t - d_t <= 0: %d/%d = %.1f%% (limit < %.0f%%)"
                % (bad_den, n, 100.0 * bad_den_frac, 100.0 * MAX_BAD_DEN_FRAC))
    if bad_den_frac >= MAX_BAD_DEN_FRAC:
        ok = False
        msgs.append("B: measurement invalid - HZB rebuild dominates frame time; "
                    "criterion B cannot be evaluated")
    capped_frac = capped / n
    msgs.append("B: capped frames %d/%d = %.1f%% (limit < %.0f%%)"
                % (capped, n, 100.0 * capped_frac, 100.0 * MAX_CAPPED_FRAC))
    if capped_frac >= MAX_CAPPED_FRAC:
        ok = False
        msgs.append("B: measurement invalid - render is not GPU-bound (vsync/limiter)")

    for layer in LAYERS:
        eff = sum(1 for r in rows if r["n_occ_" + layer] >= MIN_OCC_PER_FRAME)
        frac = eff / n
        msgs.append("C/%s: effective frames %d/%d = %.1f%% (need >= %.0f%%)"
                    % (layer, eff, n, 100.0 * frac, 100.0 * MIN_EFFECTIVE_FRAC))
        if frac < MIN_EFFECTIVE_FRAC:
            ok = False
            msgs.append("C/%s: INVALID - insufficient occlusion evidence" % layer)
    return ok, msgs


def evaluate(rows, args):
    q = [r["q_t"] for r in rows]
    results = []

    # Criterion A -----------------------------------------------------------
    a_p99 = quantile_nearest_rank(q, 0.99)
    a_max = max(q)
    a_ok = a_p99 <= args.q_ms and a_max <= 3.0 * args.q_ms
    results.append({
        "name": "A",
        "ok": a_ok,
        "detail": "p99(q_t)=%s ms <= %s; max(q_t)=%s ms <= %s"
                  % (pct(a_p99), pct(args.q_ms), pct(a_max), pct(3.0 * args.q_ms)),
    })

    # Criterion B -----------------------------------------------------------
    ratios = []
    for r in rows:
        den = r["frame_t"] - r["d_t"]
        if den > 0.0:
            ratios.append(100.0 * r["q_t"] / den)
    b_p95 = quantile_nearest_rank(ratios, 0.95)
    b_ok = b_p95 is not None and b_p95 <= args.r_pct
    results.append({
        "name": "B",
        "ok": b_ok,
        "detail": "p95(q_t/(frame_t-d_t))=%.4g%% <= %s%% over %d frames"
                  % (b_p95 if b_p95 is not None else float("nan"),
                     pct(args.r_pct), len(ratios)),
    })

    # Criterion C -----------------------------------------------------------
    thresholds = {"l1": args.ldr_l1, "l2": args.ldr_l2, "l3": args.ldr_l3}
    for layer in LAYERS:
        vals = [r["ldr_" + layer] for r in rows
                if r["ldr_" + layer] is not None
                and r["n_occ_" + layer] >= MIN_OCC_PER_FRAME]
        c_p99 = quantile_nearest_rank(vals, 0.99)
        c_ok = c_p99 is not None and c_p99 <= thresholds[layer]
        results.append({
            "name": "C/" + layer,
            "ok": c_ok,
            "detail": "p99(LDR)=%s <= %s over %d effective frames"
                      % (pct(c_p99), pct(thresholds[layer]), len(vals)),
        })
    return results


def main(argv):
    ap = argparse.ArgumentParser(description="Occlusion-culling acceptance gate")
    ap.add_argument("csv", nargs="+", help="per-frame CSV(s); repeats are merged")
    ap.add_argument("--q-ms", type=float, required=True,
                    help="criterion A absolute query-time ceiling, ms")
    ap.add_argument("--r-pct", type=float, required=True,
                    help="criterion B query-time share ceiling, percent")
    ap.add_argument("--ldr-l1", type=float, required=True, help="criterion C L1 ceiling")
    ap.add_argument("--ldr-l2", type=float, required=True, help="criterion C L2 ceiling")
    ap.add_argument("--ldr-l3", type=float, required=True, help="criterion C L3 ceiling")
    ap.add_argument("--vblank-ms", type=float, required=True,
                    help="display vblank period, ms (for the GPU-bound guard)")
    args = ap.parse_args(argv)

    for name in ("q_ms", "r_pct", "ldr_l1", "ldr_l2", "ldr_l3", "vblank_ms"):
        if getattr(args, name) <= 0:
            print("INVALID: --%s must be > 0" % name.replace("_", "-"))
            return 2
    if not (args.ldr_l3 <= args.ldr_l2 <= args.ldr_l1):
        print("INVALID: threshold configuration - require LDR_L1 >= LDR_L2 >= LDR_L3, "
              "got %g / %g / %g" % (args.ldr_l1, args.ldr_l2, args.ldr_l3))
        return 2

    try:
        rows = load(args.csv)
    except (OSError, RowError) as exc:
        print("INVALID: %s" % exc)
        return 2

    measure_ok, measure_msgs = check_measurement(rows, args.vblank_ms)
    for m in measure_msgs:
        print(m)

    results = evaluate(rows, args)
    for r in results:
        print("%s %s: %s" % ("PASS" if r["ok"] else "FAIL", r["name"], r["detail"]))

    all_ok = measure_ok and all(r["ok"] for r in results)
    if not measure_ok:
        print("INVALID: measurement validity guards failed; rerun, do not pass/fail")
        return 2
    if all_ok:
        print("PASS: all criteria met")
        return 0
    print("FAIL: at least one criterion not met (see above)")
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
