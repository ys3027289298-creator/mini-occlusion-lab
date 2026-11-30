#!/usr/bin/env python3
"""Reproduce the determinism checks and the per-frame difference tables.

Prints plain text; the decision numbers themselves come from decide.py.
Usage (from bench/): python3 -I verify.py
"""
import itertools
import os
import statistics
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
OCC = os.path.join(HERE, "occ")
MAX_OBJ = 4096
STRIDE = (MAX_OBJ + 7) // 8
F = 400


def run(mode, **kw):
    with tempfile.TemporaryDirectory() as td:
        bp = os.path.join(td, "b.bin")
        cmd = [OCC, "--mode", mode, "--frames", str(F),
               "--workers", str(kw.get("workers", 4)),
               "--heavy", str(kw.get("heavy", 128)),
               "--jitter", str(kw.get("jitter", 4000)),
               "--budget", str(kw.get("budget", 10 ** 9)),
               "--seed", str(kw.get("seed", 1)),
               "--forder", str(kw.get("forder", 0)),
               "--trace", str(kw.get("trace", 0)),
               "--ulp", str(kw.get("ulp", 0.0)),
               "--dist", str(kw.get("dist", 0)),
               "--bits-out", bp]
        out = subprocess.run(cmd, check=True, capture_output=True,
                             text=True).stdout
        m = dict(l.split("=", 1) for l in out.splitlines() if "=" in l)
        return m, open(bp, "rb").read()


def bits(d):
    return [d[f * STRIDE:(f + 1) * STRIDE] for f in range(F)]


def diff(a, b):
    A, B = bits(a), bits(b)
    pf = [sum(bin(u ^ v).count("1") for u, v in zip(A[f], B[f])) for f in range(F)]
    return sum(pf), sum(1 for x in pf if x), max(pf)


def main():
    print("E1 same replay twice -> per-frame exact visible-set diff")
    m, ref = run("sync")
    _, ref2 = run("sync")
    d, fr, mx = diff(ref, ref2)
    print(f"  sync vs sync                 : total={d} frames={fr} max_frame={mx}")
    worst = 0
    for w, sd in itertools.product((1, 2, 4, 8, 16), (11, 77, 203)):
        _, b = run("async-sorted", workers=w, seed=sd, budget=4000)
        d, fr, mx = diff(ref, b)
        worst = max(worst, d)
        print(f"  sorted w={w:<2d} seed={sd:<3d}       : total={d} frames={fr} max_frame={mx}")
    for tr in (0, 1, 2):
        _, b = run("async-sorted", trace=tr, seed=9, budget=4000)
        d, fr, mx = diff(ref, b)
        print(f"  sorted trace={tr}             : total={d} frames={fr} max_frame={mx}")
    for B in (250, 1000, 2000, 3500):
        _, b = run("async-sorted", budget=B, seed=555)
        d, fr, mx = diff(ref, b)
        print(f"  sorted budget={B:<5d}us      : total={d} frames={fr} max_frame={mx}")
    print(f"  worst sorted divergence vs sync = {worst}")
    _, a = run("async-raw", seed=11, budget=2000)
    _, a2 = run("async-raw", seed=11, budget=2000)
    d, _, _ = diff(a, a2)
    print(f"  raw same seed twice          : total={d} (same seed must reproduce)")
    for sd in (77, 203):
        _, x = run("async-raw", seed=sd, budget=2000)
        d, fr, mx = diff(a, x)
        print(f"  raw seed 11 vs {sd:<3d}        : total={d} frames={fr} max_frame={mx}")

    print()
    print("E5 float accumulation order (the counterexample)")
    _, f0 = run("sync", forder=0)
    _, f1 = run("sync", forder=1)
    d, fr, mx = diff(f0, f1)
    print(f"  natural order 0 vs 1         : total={d} frames={fr} max_frame={mx}")
    base = bits(ref)
    for u in (0.0, 1e-7, 1e-6, 5e-6, 1e-5, 5e-5, 1e-4):
        _, ub = run("sync", ulp=u)
        pf = [sum(bin(x ^ y).count("1") for x, y in zip(base[f], bits(ub)[f]))
              for f in range(F)]
        s = sorted(pf)
        print(f"  ulp={u:<8g} total={sum(pf):5d} mean/frame={sum(pf)/F:6.3f}"
              f" p95={s[int(F*0.95)]} p99={s[int(F*0.99)]} max={max(pf)}")


if __name__ == "__main__":
    main()
