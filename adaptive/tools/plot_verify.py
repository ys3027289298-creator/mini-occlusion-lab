#!/usr/bin/env python3
"""Render the two-feature plane from replay.csv and report where each scene
class actually lands.

Reads data/scenes.csv produced by build/replay. The plane is the verification:
a class on the conservative end must sit at low phi / high m; a class on the
aggressive end at high phi / low m. If both classes collapse into the middle,
the features do not separate them and the design is wrong regardless of how
clean the map looks.

The two grey curves are iso-aggressiveness contours (s = 0.25 and s = 0.75,
the two breakpoints of the margin map). They are computed with the same
formulas as src/adaptive.c; the constants are duplicated here for the drawing
only and must match include/adaptive.h.
"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
matplotlib.rcParams["font.family"] = ["Noto Sans CJK SC", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

INK = "#0b0b0b"
INK2 = "#52514e"
MUTED = "#898781"
GRID = "#e1e0d9"
SURFACE = "#fcfcfb"
CORRIDOR = "#2a78d6"   # slot 1
PLAIN = "#eb6834"      # slot 2

# from include/adaptive.h
PHI0, PHI1 = 0.0125, 0.3823
M0, M1 = 0.600, 0.030
XLIM = (5e-3, 2.0)
YLIM = (0.01, 2.0)


def e_phi(phi):
    return np.clip((phi - PHI0) / (PHI1 - PHI0), 0.0, 1.0)


def e_m(m):
    return np.clip((m - M0) / (M1 - M0), 0.0, 1.0)


def load(path):
    out = {}
    for r in csv.DictReader(open(path, encoding="utf-8")):
        out.setdefault(r["scenario"], []).append(
            dict(frame=int(r["frame"]), phi=float(r["phi"]), m=float(r["m"]),
                 s=float(r["s"]), level=int(r["level"]), occ=int(r["occlusion"]),
                 margin=float(r["margin"])))
    return out


def main(csv_path, png_path):
    data = load(csv_path)
    fig, ax = plt.subplots(figsize=(8.8, 5.8), dpi=160)
    fig.patch.set_facecolor(SURFACE)
    ax.set_facecolor(SURFACE)
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlim(*XLIM)
    ax.set_ylim(*YLIM)

    # iso-s contours: phi = PHI0 + s/e_m * (PHI1-PHI0), drawn where defined
    m_grid = np.logspace(np.log10(YLIM[0]), np.log10(YLIM[1]), 400)
    for s_iso, name in ((0.25, "s = 0.25"), (0.75, "s = 0.75")):
        with np.errstate(divide="ignore", invalid="ignore"):
            phi_iso = PHI0 + (s_iso / e_m(m_grid)) * (PHI1 - PHI0)
        ok = (e_m(m_grid) > 0) & (phi_iso <= XLIM[1])
        if not np.any(ok):
            continue
        ax.plot(phi_iso[ok], m_grid[ok], color="#b9b8b1", lw=1.2, zorder=2)
        idx = int(np.argmax(ok & (m_grid > 0.03)))
        ax.annotate(name, xy=(phi_iso[idx], m_grid[idx]),
                    xytext=(-2, 0), textcoords="offset points",
                    color=MUTED, fontsize=8, ha="right", va="center")

    # the four ramp endpoints, as hairlines
    for x in (PHI0, PHI1):
        ax.axvline(x, color=GRID, lw=1, zorder=1)
    for y in (M0, M1):
        ax.axhline(y, color=GRID, lw=1, zorder=1)

    colors = {"corridor": CORRIDOR, "plain": PLAIN}
    labels_cn = {"corridor": "走廊 corridor", "plain": "平原 plain"}
    for sc, pts in data.items():
        for half, filled, alpha in (("calib", False, 0.55), ("valid", True, 1.0)):
            sel = [p for p in pts if (p["frame"] < 60) == (half == "calib")]
            ax.scatter([p["phi"] for p in sel], [p["m"] for p in sel],
                       s=28, facecolor=colors[sc] if filled else "none",
                       edgecolor=colors[sc], linewidth=1.0, alpha=alpha,
                       zorder=3)

    handles = [Line2D([], [], marker="o", linestyle="", markersize=7,
                      markerfacecolor=colors[sc], markeredgecolor=colors[sc],
                      label=labels_cn[sc]) for sc in data]
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.12),
              ncol=2, frameon=False, fontsize=10)

    ax.set_xlabel("遮挡物占屏幕比例  φ", color=INK2, fontsize=10)
    ax.set_ylabel("物体帧间平均位移  m  (m/frame)", color=INK2, fontsize=10)
    ax.set_title("两特征平面上的实际落点", color=INK, fontsize=13,
                 loc="left", pad=10)
    fig.text(0.5, 1.01,
             "走廊落右下（很会遮、还不动），平原落左上（不怎么遮、动得快）；灰线为 s = 0.25 / 0.75 等值线",
             color=MUTED, fontsize=9, ha="center", va="bottom")

    # endpoint values in clear spots, not four colliding callouts
    ax.text(PHI1 * 1.12, 1.5, f"φ₁ = {PHI1:g}", color=MUTED, fontsize=8,
            ha="left", va="top")
    ax.text(PHI0 * 0.88, 0.012, f"φ₀ = {PHI0:g}", color=MUTED, fontsize=8,
            ha="right", va="bottom")
    ax.text(XLIM[0] * 1.10, 0.55, f"m₀ = {M0:g}", color=MUTED, fontsize=8,
            ha="left", va="center")
    ax.text(XLIM[0] * 1.10, 0.033, f"m₁ = {M1:g}", color=MUTED, fontsize=8,
            ha="left", va="center")

    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=MUTED, labelsize=9)
    ax.grid(True, which="major", color=GRID, lw=0.6, zorder=0)
    ax.set_axisbelow(True)

    fig.tight_layout()
    fig.savefig(png_path, facecolor=SURFACE, bbox_inches="tight")
    print(f"wrote {png_path}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
