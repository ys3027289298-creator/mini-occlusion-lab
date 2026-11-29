#!/usr/bin/env python3
"""Print the verification verdict from data/scenes.csv.

The plot is for the eye; this is the part that fails loudly. It answers the
question the design has to pass: do the corridor and the plain land at the two
ends of the map, on data the thresholds were not fitted to?

Split: frames 0-59 calibrate (thresholds come from these), frames 60-119 are
held out. A class that only looks separated on its calibration half has been
fitted, not measured.
"""
import csv
import sys

# from include/adaptive.h
PHI0, PHI1 = 0.0125, 0.3823
M0, M1 = 0.600, 0.030


def e_phi(p):
    return min(max((p - PHI0) / (PHI1 - PHI0), 0.0), 1.0)


def e_m(m):
    return min(max((m - M0) / (M1 - M0), 0.0), 1.0)


def pct(vals, q):
    v = sorted(vals)
    if not v:
        return float("nan")
    k = (len(v) - 1) * q / 100.0
    lo = int(k)
    hi = min(lo + 1, len(v) - 1)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def main(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    by = {}
    for r in rows:
        by.setdefault(r["scenario"], []).append(r)

    print(f"thresholds  phi0={PHI0:g} phi1={PHI1:g}  "
          f"m0={M0:g} m1={M1:g} (m in m/frame)")
    print(f"{'class':10s} {'half':6s} {'n':>3s} "
          f"{'phi p5':>8s} {'phi p50':>8s} {'m p50':>8s} {'m p95':>9s} "
          f"{'s p5':>6s} {'s p50':>6s} {'s p95':>6s} {'occ':>4s} {'lvl p50':>8s}")

    stats = {}
    for sc in ("corridor", "plain"):
        for half, lo, hi in (("calib", 0, 60), ("valid", 60, 120)):
            sel = [r for r in by.get(sc, []) if lo <= int(r["frame"]) < hi]
            phi = [float(r["phi"]) for r in sel]
            m = [float(r["m"]) for r in sel]
            s = [float(r["s"]) for r in sel]
            lvl = [float(r["level"]) for r in sel]
            occ = sum(int(r["occlusion"]) for r in sel) / len(sel) if sel else 0.0
            stats[(sc, half)] = dict(phi_p5=pct(phi, 5), phi_p50=pct(phi, 50),
                                     phi_p95=pct(phi, 95),
                                     m_p5=pct(m, 5), m_p50=pct(m, 50),
                                     m_p95=pct(m, 95),
                                     s_p5=pct(s, 5), s_p50=pct(s, 50),
                                     s_p95=pct(s, 95), occ=occ,
                                     lvl=pct(lvl, 50))
            print(f"{sc:10s} {half:6s} {len(sel):3d} "
                  f"{pct(phi,5):8.4f} {pct(phi,50):8.4f} {pct(m,50):8.3f} {pct(m,95):9.3f} "
                  f"{pct(s,5):6.3f} {pct(s,50):6.3f} {pct(s,95):6.3f} "
                  f"{occ:4.2f} {pct(lvl,50):8.1f}")

    # the pass condition, on the held-out half
    c = stats[("corridor", "valid")]
    p = stats[("plain", "valid")]
    ok = True

    def line(name, cond, detail):
        nonlocal ok
        ok = ok and cond
        print(f"  {'PASS' if cond else 'FAIL'}  {name}: {detail}")

    print("\nheld-out verification (frames 60-119, thresholds fitted on 0-59)")
    line("corridor lands aggressive",
         c["s_p5"] >= 0.75,
         f"corridor s p5 = {c['s_p5']:.3f}, need >= 0.75")
    line("plain lands conservative",
         p["s_p95"] <= 0.25,
         f"plain s p95 = {p['s_p95']:.3f}, need <= 0.25")
    line("corridor enables HZB",
         c["occ"] >= 0.95,
         f"corridor occlusion frames = {c['occ']:.0%}")
    line("plain skips HZB",
         p["occ"] <= 0.05,
         f"plain occlusion frames = {p['occ']:.0%}")
    line("corridor queries fine levels",
         c["lvl"] <= 1,
         f"corridor median level = {c['lvl']:.0f}, need <= 1")
    line("plain queries coarse levels",
         p["lvl"] >= 2,
         f"plain median level = {p['lvl']:.0f}, need >= 2")
    line("corridor margin small",
         c["s_p50"] > 0.75,
         f"corridor median s = {c['s_p50']:.3f} (margin in its aggressive segment)")
    # Separation is judged by the gap between the two classes, not by each
    # class crossing the other's threshold: the thresholds are p5/p95 of the
    # calibration halves by construction, so requiring the held-out data to
    # cross them exactly would be circular. What must hold is that the classes
    # do not overlap at all on the held-out half.
    phi_ratio = c["phi_p5"] / max(p["phi_p95"], 1e-9)
    m_ratio = max(p["m_p5"], 1e-9) / max(c["m_p95"], 1e-9)
    line("phi separates the classes",
         phi_ratio >= 2.0 and c["phi_p5"] > p["phi_p95"],
         f"corridor phi p5 / plain phi p95 = {phi_ratio:.1f}x (need >= 2x, no overlap)")
    line("m separates the classes",
         m_ratio >= 2.0 and p["m_p5"] > c["m_p95"],
         f"plain m p5 / corridor m p95 = {m_ratio:.1f}x (need >= 2x, no overlap)")
    line("no class sits in the middle",
         c["s_p5"] > 0.5 and p["s_p95"] < 0.5,
         f"corridor s p5 = {c['s_p5']:.2f} > 0.5, plain s p95 = {p['s_p95']:.2f} < 0.5")

    print(f"\nverdict={'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
