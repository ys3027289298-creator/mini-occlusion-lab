#!/usr/bin/env python3
"""
Shadow-map "bright speckle" mechanism simulation (revised model).

Why two simulations are needed
------------------------------
A point-sampled, nearest-neighbour shadow map cannot leak light *laterally*
past a true silhouette: the last caster texel always has its center inside
the caster.  So bright dots near two close objects come from one of two
distinct mechanisms, each with its own law for dot count N vs gap g:

  (1) DEPTH QUANTIZATION (hard point test).
      Depth is stored with finite resolution q (including the bias margin).
      When the caster/receiver depth separation along a light ray is smaller
      than q, the comparison z_receiver - bias > z_stored flips on individual
      receiver pixels.  Near contact the separation grows with lateral
      distance as d = g + r^2/(2R):
        - line contact (cylinder/edge profile, count = band length):
          N(g) ~ sqrt(1 - g/q)     hard cutoff at g0 = q
        - patch contact (sphere on plane, count = band area):
          N(g) ~ 1 - g/q           linear ramp, same cutoff g0 = q
      Bias and resolution only move q; they cannot remove the band.

  (2) FOOTPRINT DILATION (PCF / bilinear / HZB min-pyramid).
      Filtering or a min-depth pyramid lets a caster-depth texel influence
      samples up to kernel radius k outside the true silhouette.  Along a
      straight edge the conflicted band width is (k+1) - g texels:
          N(g) ~ max(0, 1 - g / p)       linear ramp, cutoff p = k+1 texels
      Curved edges give the sqrt envelope of mechanism (1) for the same
      geometric reason.

The proposed hypothesis, P(same texel) ~ texel/gap ~ 1/g, is also tested
directly in experiment A: on a uniform integer grid the exact probability is
a TENT with a hard cutoff, never 1/g.
"""
import numpy as np

rng = np.random.default_rng(42)

# ---------------------------------------------------------------- experiment A
def same_texel_probability(g, n_phase=200_000):
    """Fraction of random phases for which floor(phi) == floor(phi + g)."""
    phi = rng.random(n_phase)
    return np.mean(np.floor(phi).astype(int) == np.floor(phi + g).astype(int))


gA = np.linspace(0.0, 2.0, 21)
pA_meas = np.array([same_texel_probability(g) for g in gA])
pA_theory = np.maximum(0.0, 1.0 - gA)

# ---------------------------------------------------------------- experiment B
def conflict_quantized_1d(R, g, q, n_phase=40):
    """Mechanism (1a): hard point test, line contact (cylinder / edge profile).

    Caster surface lifted by gap g above the receiver; along one cross-section
    the ray-depth separation at lateral distance x is d(x) = g + x^2/(2R).
    The shadow test flips to lit on texels with d < q (one stored depth step,
    including bias).  Count flipped texel columns on a 1D grid, phase-averaged.
    Analytical answer: 2 sqrt(2R(q-g)) -> sqrt envelope, cutoff at g = q."""
    win = int(np.ceil(np.sqrt(2 * R * q))) + 2
    counts = []
    for phi in np.linspace(0.0, 1.0, n_phase, endpoint=False):
        x = np.arange(-win, win) + 0.5 - phi
        counts.append(int(np.sum(g + x**2 / (2.0 * R) < q)))
    return np.mean(counts)


def conflict_quantized_2d(R, g, q, n_phase=16):
    """Mechanism (1b): hard point test, patch contact (sphere on plane).

    Same depth law in two dimensions: d(r) = g + r^2/(2R).  Count flipped
    texels over the 2D grid.  Analytical answer: pi r0^2 = 2 pi R (q-g),
    a LINEAR ramp with the same cutoff at g = q; only the amplitude carries R."""
    win = int(np.ceil(np.sqrt(2 * R * q))) + 2
    counts = []
    for phi in np.linspace(0.0, 1.0, n_phase, endpoint=False):
        idx = np.arange(-win, win) + 0.5 - phi
        x, y = np.meshgrid(idx, idx)
        counts.append(int(np.sum(g + (x**2 + y**2) / (2.0 * R) < q)))
    return np.mean(counts)


def conflict_dilated(g, k=1, n_phase=40, L=60):
    """Mechanism (2): dilation radius k texels (PCF kernel / HZB levels).

    Caster silhouette rasterized at x<0, dilated symmetrically so blocked
    samples reach k texels past the edge (the last caster center is itself
    ~0.5 texel inside, hence the hard cutoff is k+1 texels).  A receiver
    texel at distance g is a bright dot while g stays below that reach;
    the conflicted band width is max(0, k+1-g), multiplied by edge length L.
    Phase-averaged to smooth the top-left jitter."""
    phases = np.linspace(0.0, 1.0, n_phase, endpoint=False)
    counts = []
    for phi in phases:
        centers = np.arange(-8, 24) + 0.5 - phi
        blocked = centers < 0
        idx0 = np.where(blocked)[0]
        dil = np.zeros_like(blocked)
        for d in range(-k, k + 1):
            j = idx0 + d
            j = j[(j >= 0) & (j < blocked.size)]
            dil[j] = True
        # count blocked texels on the receiver side of the gap only
        receiver = (centers >= g) & (centers <= k + 1.5)
        counts.append(L * np.sum(dil & receiver))
    return np.mean(counts)


R, q = 80.0, 2.0                                 # texels; depth step q (texel units)
gB = np.linspace(1e-3, 1.6 * q, 30)
q1d = np.array([conflict_quantized_1d(R, g, q) for g in gB])
q2d = np.array([conflict_quantized_2d(R, g, q) for g in gB])
dil1 = np.array([conflict_dilated(g, k=1) for g in gB])
dil2 = np.array([conflict_dilated(g, k=2) for g in gB])

q1d_n = q1d / q1d[0]
q2d_n = q2d / q2d[0]
dil1_n = dil1 / np.maximum(dil1[0], 1e-9)
dil2_n = dil2 / np.maximum(dil2[0], 1e-9)
g0_theory = q                                     # all laws cut off at one depth step

# ----------------------------------------------------------------- model fits
def fit_models(g, y, gmax_fit):
    m = (g > 1e-6) & (g <= gmax_fit)
    gf, yf = g[m], y[m]

    c_inv = np.sum(yf / gf) / np.sum(1.0 / gf**2)
    A = np.vstack([np.ones_like(gf), -gf]).T
    a, b = np.linalg.lstsq(A, yf, rcond=None)[0]
    p_lin = a / b
    grid = np.linspace(gf.max() * 1.01, gf.max() * 4.0, 400)
    sse_sqrt = [np.sum((yf - np.sqrt(np.maximum(0.0, 1 - gf / p))) ** 2)
                for p in grid]
    p_sqrt = grid[int(np.argmin(sse_sqrt))]
    return {
        "1/g (no cutoff)": (np.sum((yf - c_inv / gf) ** 2),
                            c_inv / np.maximum(gB, 1e-9), None),
        "linear 1-g/p": (np.sum((yf - (1 - gf / p_lin)) ** 2),
                         np.maximum(0.0, 1 - gB / p_lin), p_lin),
        "sqrt(1-g/p)": (np.min(sse_sqrt),
                        np.sqrt(np.maximum(0.0, 1 - gB / p_sqrt)), p_sqrt),
    }


fits_q = fit_models(gB, q1d_n, gmax_fit=0.85 * g0_theory)
fits_d = fit_models(gB, dil1_n, gmax_fit=1.7)

print("== A: same-texel probability (Monte Carlo vs exact tent) ==")
for g, m, t in zip(gA[::4], pA_meas[::4], pA_theory[::4]):
    print(f"  g={g:0.2f} tex  measured={m:0.4f}  max(0,1-g)={t:0.4f}")
print("  -> hard cutoff at 1 texel; a uniform grid never produces 1/g")

print(f"\n== B1: depth-quantization dots, R={R}, q={q}, cutoff g0=q={g0_theory:0.2f} ==")
for name, (sse, _, p) in fits_q.items():
    extra = f"  fitted cutoff={p:0.2f}" if p else ""
    print(f"  {name:18s} SSE={sse:0.5f}{extra}")

print("\n== B2: dilation dots, kernel radius k=1 (cutoff should be ~k+1=2 tex) ==")
for name, (sse, _, p) in fits_d.items():
    extra = f"  fitted cutoff={p:0.2f}" if p else ""
    print(f"  {name:18s} SSE={sse:0.5f}{extra}")

print("\n== observed zero crossings ==")
for label, y in [("quantized, line contact (sqrt)", q1d_n),
                 ("quantized, patch contact (linear)", q2d_n),
                 ("dilation k=1", dil1_n), ("dilation k=2", dil2_n)]:
    hit = np.where(y <= 1e-6)[0]
    print(f"  {label:34s} zero at g={gB[hit[0]] if hit.size else float('nan'):0.2f} tex")

# ---------------------------------------------------------------------- plot
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BLUE, ORANGE, GREEN, INK2 = "#2a78d6", "#eb6834", "#1baf7a", "#52514e"
plt.rcParams.update({
    "font.size": 10, "axes.edgecolor": "#d8d6d0", "axes.labelcolor": "#0b0b0b",
    "xtick.color": INK2, "ytick.color": INK2, "axes.grid": True,
    "grid.color": "#e8e6e0", "grid.linewidth": 0.8, "axes.axisbelow": True,
})

fig, axes = plt.subplots(1, 3, figsize=(15, 4.6))

ax = axes[0]
ax.plot(gA, pA_theory, color=BLUE, lw=2, label="exact: max(0, 1-g) tent")
ax.scatter(gA, pA_meas, s=26, color=ORANGE, zorder=3, label="Monte Carlo")
gi = np.linspace(0.12, 2.0, 50)
ax.plot(gi, 0.25 / gi, color=INK2, lw=1.5, ls="--", label="1/g (your hypothesis)")
ax.set_xlabel("gap g  [texels]")
ax.set_ylabel("P(two points share one texel)")
ax.set_title("A. Same-texel probability: tent with cutoff at 1 texel")
ax.legend(frameon=False, fontsize=8.5)

ax = axes[1]
ax.plot(gB, q1d_n, color=ORANGE, lw=2, label="sim: quantized, line contact")
ax.plot(gB, np.sqrt(np.maximum(0.0, 1 - gB / g0_theory)), color=BLUE, lw=1.6, ls="--",
        label=f"sqrt(1-g/q), cutoff q={g0_theory:0.1f}")
ax.plot(gB, q2d_n, color="#e87ba4", lw=2, label="sim: quantized, sphere-plane (2D)")
ax.plot(gB, dil1_n, color=GREEN, lw=2, label="sim: PCF/HZB dilation k=1")
ax.set_xlabel("gap g  [texels]")
ax.set_ylabel("bright dots  / value at g=0")
ax.set_title("B. Every mechanism has a hard cutoff")
ax.legend(frameon=False, fontsize=8.0)

ax = axes[2]
sel = (gB >= 0.1) & (gB <= 0.85 * g0_theory)
ax.scatter(gB[sel], q1d_n[sel], s=28, color=ORANGE, zorder=3,
           label="line-contact data (narrow window)")
for name, (_, curve, _), c in zip(fits_q.keys(), fits_q.values(),
                                  [INK2, GREEN, BLUE]):
    ax.plot(gB[sel], curve[sel], color=c, lw=1.7,
            ls="--" if name.startswith("1/g") else "-", label=name)
ax.set_xlabel("gap g  [texels]")
ax.set_ylabel("normalized dot count")
ax.set_ylim(0.35, 1.02)
ax.set_title("C. In a narrow window, 1/g already fails; linear vs sqrt stay close")
ax.legend(frameon=False, fontsize=8.0)

fig.tight_layout(w_pad=2.0)
out = "/home/ys/feedback/uidreczz28fnAXsKCqs/analysis/shadow_bright_dots.png"
fig.savefig(out, dpi=160, bbox_inches="tight")
print(f"\nchart -> {out}")
