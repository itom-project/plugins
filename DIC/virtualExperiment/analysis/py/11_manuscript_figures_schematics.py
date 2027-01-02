"""
11_manuscript_figures_schematics.py - manuscript figures 1 (virtual experiment / image formation) and 3 (split-plot design).

Journal rules (MST / IOP): final width 15 cm (double column), text 8-12 pt at final size, panel labels (a), (b), ...,
colour never the only carrier of information, scale bars on image panels. Figures are written at exactly 15 cm width
(no tight bounding box), so the sizes below are the printed sizes.

Input : analysis/manuscript_figures/inputs/fig_inputs_F1.npz
Output: analysis/manuscript_figures/Fig01_virtual_experiment.(pdf|png), Fig03_splitplot_design.(pdf|png)
Usage : python 11_manuscript_figures_schematics.py [PHASEC_DIR]
"""
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle

BASE = sys.argv[1] if len(sys.argv) > 1 else r"F:/DIC/phaseC_2026"
FIG = os.path.join(BASE, "analysis", "manuscript_figures")
INP = os.path.join(FIG, "inputs")
CM = 1 / 2.54
W = 15.0                                  # final width (cm)
FS, FS_T, FS_TAG = 8, 9, 10               # body text, titles, panel labels (pt)
INK, INK2, LINE = "#191919", "#555555", "#9a9a9a"
BLUE, ORANGE = "#1757ac", "#c4521c"
SEQ = LinearSegmentedColormap.from_list("seq_blue", ["#f4f8fe", "#9dc8f7", "#338ced", "#1757ac", "#0e3d7e"])
plt.rcParams.update({"font.family": ["Inter", "DejaVu Sans"], "font.size": FS, "axes.edgecolor": LINE,
                     "axes.linewidth": 0.5, "text.color": INK, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "xtick.labelsize": FS, "ytick.labelsize": FS,
                     "pdf.fonttype": 42, "svg.fonttype": "none"})


def save(fig, name):
    for ext, kw in (("pdf", {}), ("png", {"dpi": 300})):
        fig.savefig(os.path.join(FIG, f"{name}.{ext}"), facecolor="white", **kw)
    plt.close(fig)
    print("written", name)


def tag(fig, x_cm, y_cm, H, label):
    fig.text(x_cm / W, 1 - y_cm / H, label, fontsize=FS_TAG, va="top", ha="left")


# =====================================================================================================================
# Figure 1 - (a) image formation chain, (b) textures, (c) load fields
# =====================================================================================================================
d = np.load(os.path.join(INP, "fig_inputs_F1.npz"))
H = 7.3
fig = plt.figure(figsize=(W * CM, H * CM))
tag(fig, 0.0, 0.05, H, "(a)")

# (a) five boxes in a row; every line <= 16 characters at 8 pt
steps = [("Scene", ["speckle: spots", "photos: RAW,", "binned"]),
         ("Deformation", ["pre-image of", "x = X + u(X)", "UT, PB, DC"]),
         ("Pixel area", ["4×4 sub-samples", "fine grid,", "cubic spline"]),
         ("Sensor noise", ["var ∝ 1 + 0.029 I", "σ = 0 or 2", "grey levels"]),
         ("Quantisation", ["8 bit, rounding", "and clipping", "(both images)"])]
x0, y_top, bw, bh, gap = 0.7, 0.55, 2.62, 2.35, 0.21     # cm
for i, (t, lines) in enumerate(steps):
    x = x0 + i * (bw + gap)
    ec = BLUE if i in (0, 2) else LINE
    lw = 1.1 if i in (0, 2) else 0.6
    fig.patches.append(FancyBboxPatch((x / W, 1 - (y_top + bh) / H), bw / W, bh / H, transform=fig.transFigure,
                                      boxstyle="round,pad=0,rounding_size=0.008", lw=lw, ec=ec, fc="white"))
    fig.text((x + 0.15) / W, 1 - (y_top + 0.18) / H, t, fontsize=FS_T, weight="bold", va="top")
    for j, line in enumerate(lines):
        fig.text((x + 0.15) / W, 1 - (y_top + 0.85 + 0.45 * j) / H, line, fontsize=FS, color=INK2, va="top")
    if i < len(steps) - 1:
        fig.patches.append(FancyArrowPatch(((x + bw + 0.02) / W, 1 - (y_top + bh / 2) / H),
                                           ((x + bw + gap - 0.02) / W, 1 - (y_top + bh / 2) / H),
                                           transform=fig.transFigure, arrowstyle="-|>", mutation_scale=6, lw=0.7, color=INK2))

# (b) textures and (c) load fields: six square panels
side, gx, yb = 1.5, 0.16, 3.6              # panel side, gap, top of panels (cm)
xs = [0.7 + k * (side + gx) for k in range(5)] + [0.7 + 5 * (side + gx) + 0.5 + k * (side + gx) for k in range(3)]
tag(fig, 0.0, yb - 0.55, H, "(b)")
tag(fig, xs[5] - 0.55, yb - 0.55, H, "(c)")
c, h = 256, 64
for k, (key, lab, mig) in enumerate([("speckle", "S", 21.5), ("DSC_0012", "C1", 12.7), ("DSC_0083", "C2", 3.5), ("beam_nat", "C3", 4.8), ("beam_led", "C4", 12.3)]):
    a = fig.add_axes([xs[k] / W, 1 - (yb + side) / H, side / W, side / H])
    a.imshow(np.clip(d[key][c - h:c + h, c - h:c + h], 0, 255), cmap="gray", vmin=0, vmax=255, interpolation="nearest")
    a.set_xticks([]); a.set_yticks([])
    a.set_title(lab, fontsize=FS_T, weight="bold", loc="left", pad=3)
    a.text(0.03, 0.03, f"MIG {mig:g}", transform=a.transAxes, fontsize=FS, color=INK, va="bottom",
           bbox=dict(boxstyle="square,pad=0.15", fc="white", ec="none", alpha=0.9))
    # scale bar 33 px (one subset of the middle size) with a white backing for contrast on every texture
    a.add_patch(Rectangle((2 * h - 62, 2), 60, 34, color="white", alpha=0.9))
    a.add_patch(Rectangle((2 * h - 27 - 16.5, 6), 33, 3, color=INK))
    a.text(2 * h - 32, 12, "33 px", color=INK, fontsize=FS, ha="center", va="top")

roi = float(d["roi"][0]); m = d["UT_ux"].shape[0]
ext = [-roi / 2, roi / 2, roi / 2, -roi / 2]
g = np.linspace(-roi / 2, roi / 2, m); GX, GY = np.meshgrid(g, g); sl = slice(4, m, 10)
for k, (key, lab) in enumerate([("UT", "tension"), ("PB", "bending"), ("DC", "disc")]):
    a = fig.add_axes([xs[5 + k] / W, 1 - (yb + side) / H, side / W, side / H])
    ux, uy = d[key + "_ux"], d[key + "_uy"]
    mag = np.hypot(ux, uy)
    im = a.imshow(mag, cmap=SEQ, extent=ext, vmin=0, vmax=np.nanmax(mag), interpolation="bilinear")
    a.quiver(GX[sl, sl], GY[sl, sl], ux[sl, sl], uy[sl, sl], color=INK, width=0.009, scale=np.nanmax(mag) * 9,
             headwidth=3.5, headlength=4)
    a.set_xticks([]); a.set_yticks([])
    a.set_title(f"{key}", fontsize=FS_T, weight="bold", loc="left", pad=3)
    cax = fig.add_axes([xs[5 + k] / W, 1 - (yb + side + 0.42) / H, side / W, 0.14 / H])
    cb = fig.colorbar(im, cax=cax, orientation="horizontal")
    cb.outline.set_linewidth(0.4); cb.ax.tick_params(labelsize=FS, length=2, width=0.4, pad=1)
    cb.locator = matplotlib.ticker.MaxNLocator(2); cb.update_ticks()
    if k == 0:
        cb.set_label("|u| (px)", fontsize=FS, labelpad=1)
save(fig, "Fig01_virtual_experiment")

# =====================================================================================================================
# Figure 3 - split-plot structure; three columns, lines <= 27 characters at 8 pt
# =====================================================================================================================
H = 7.7
fig = plt.figure(figsize=(W * CM, H * CM))
cols = [
    (0.03, 4.12, LINE, "#f6f6f6", INK2, "Texture realisation",
     ["randomisation unit (subject)", "5 textures × 5 = 25"],
     [("Speckle", ["new random seed", "per realisation"]),
      ("Concrete 1 to 4", ["5 windows from RAW", "photos per texture"])],
     ["random effect: between", "realisations"]),
    (4.7, 4.6, BLUE, "#eef4fc", BLUE, "Whole plot: image pair",
     ["factors applied to images", "12 pairs per realisation"],
     [("Block 1 (sub-pixel shift)", ["noise σ {0, 2}", "× shift {0, 0.1, …, 0.5 px}"]),
      ("Block 2 (deformation)", ["load {UT, PB, DC}", "× level {0.005, 0.02}", "× noise σ {0, 2}"])],
     ["error: realisation ×", "whole-plot factors"]),
    (9.85, 5.08, ORANGE, "#fdf1ea", ORANGE, "Sub-plot: DIC settings",
     ["every setting runs on", "every image pair"],
     [("Block 1: 16 settings", ["approach {SS2, Q4}", "× interp. {BL, B3, B5, B7}", "× size {17, 33 px}"]),
      ("Block 2: 108 settings", ["approach {SS1, SS2, Q4}", "× interp. {BL, B3, B5}", "× optimiser {GN, LM}",
                                 "× criterion {ZNSSD, SSD}", "× size {17, 33, 65 px}"])],
     ["error: residual within pairs", "runs: 4 800 + 32 400"]),
]
LH = 0.40                                   # line height (cm) at 8 pt
y0, bh = 0.08, 7.5
for (x, w, ec, fc, ecol, title, sub, items, err) in cols:
    fig.patches.append(FancyBboxPatch((x / W, 1 - (y0 + bh) / H), w / W, bh / H, transform=fig.transFigure,
                                      boxstyle="round,pad=0,rounding_size=0.01", lw=1.0, ec=ec, fc=fc))
    tx = (x + 0.2) / W
    y = y0 + 0.25
    fig.text(tx, 1 - y / H, title, fontsize=FS_T, weight="bold", va="top"); y += 0.55
    for line in sub:
        fig.text(tx, 1 - y / H, line, fontsize=FS, color=INK2, va="top"); y += LH
    y += 0.3
    for t, lines in items:
        fig.text(tx, 1 - y / H, t, fontsize=FS, weight="bold", va="top"); y += LH + 0.05
        for line in lines:
            fig.text(tx, 1 - y / H, line, fontsize=FS, color=INK2, va="top"); y += LH
        y += 0.3
    ye = y0 + bh - 0.25 - LH * len(err)
    for j, line in enumerate(err):
        fig.text(tx, 1 - (ye + j * LH) / H, line, fontsize=FS, color=ecol, va="top", style="italic")
for xa, xb in ((4.17, 4.68), (9.32, 9.83)):
    fig.patches.append(FancyArrowPatch((xa / W, 1 - 3.8 / H), (xb / W, 1 - 3.8 / H), transform=fig.transFigure,
                                       arrowstyle="-|>", mutation_scale=7, lw=0.8, color=INK2))
save(fig, "Fig03_splitplot_design")
