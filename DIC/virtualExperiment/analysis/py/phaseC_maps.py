# -*- coding: utf-8 -*-
"""
Phase C - maps of the systematic error (mean over the 5 replicates) for selected conditions.

Reads sysmaps_block2.npz written by phaseC_pointwise.py and draws, for one image condition, a grid of maps
(rows: approach, columns: subset / cell size) of |systematic error| with the error vectors.

Usage:  python phaseC_maps.py [condition] [interp_optimizer_criterion] [data_dir]
defaults: "texture=speckle|load=PB|level=0.02|noise=0"  "B5_LM_ZNSSD"  F:/DIC/phaseC_2026/analysis/output/data
Output: <data_dir>/../figures/maps_<condition>_<config>.png
Requires numpy and matplotlib.
"""
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

COND = sys.argv[1] if len(sys.argv) > 1 else "texture=speckle|load=PB|level=0.02|noise=0"
CFG = sys.argv[2] if len(sys.argv) > 2 else "B5_LM_ZNSSD"
DATA = sys.argv[3] if len(sys.argv) > 3 else r"F:/DIC/phaseC_2026/analysis/output/data"
APPROACH = {"SS1": "subset affine", "SS2": "subset quadratic", "FF": "full-field Q4"}
SIZES = ["17", "33", "65"]

z = np.load(os.path.join(DATA, "sysmaps_block2.npz"))
maps = {}
for a in APPROACH:
    for s in SIZES:
        key = "%s__%s_%s_%s" % (COND, a, CFG, s)
        if key not in z.files:
            raise KeyError("not found: %s" % key)
        maps[(a, s)] = z[key]
vmax = max(np.nanmax(np.hypot(m[:, 2], m[:, 3])) for m in maps.values())

fig, axes = plt.subplots(3, 3, figsize=(9, 9), constrained_layout=True)
for i, a in enumerate(APPROACH):
    for j, s in enumerate(SIZES):
        m = maps[(a, s)]
        x, y, ex, ey = m[:, 0], m[:, 1], m[:, 2], m[:, 3]
        n = int(round(np.sqrt(len(x))))
        mag = np.hypot(ex, ey).reshape(n, n)
        ax = axes[i, j]
        im = ax.imshow(mag, extent=(x.min(), x.max(), y.max(), y.min()), cmap="Blues", vmin=0, vmax=vmax)
        ax.quiver(x, y, ex, ey, color="#c0392b", angles="xy", scale_units="xy", scale=vmax / 15.0, width=0.004)
        ax.set_title("%s, %s px" % (APPROACH[a], s), fontsize=9, loc="left")
        ax.set_aspect("equal")
        ax.tick_params(labelsize=7)
fig.colorbar(im, ax=axes, shrink=0.6, label="|systematic error| (px)")
fig.suptitle("Systematic error (mean of 5 replicates): %s, %s" % (COND, CFG), fontsize=10)
out_dir = os.path.join(DATA, "..", "figures")
os.makedirs(out_dir, exist_ok=True)
name = "maps_%s_%s.png" % (COND.replace("|", "_").replace("=", ""), CFG)
fig.savefig(os.path.join(out_dir, name), dpi=200)
print("written", os.path.join(out_dir, name))
