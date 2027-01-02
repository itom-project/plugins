# -*- coding: utf-8 -*-
"""
Phase C - follow-up tests of the sub-pixel bias (supplementary material, section S8).

1. Aliasing test: block 1 with the camera model on scenes low-passed at the pixel Nyquist frequency before deformation
   (phaseC_driver.py, VERSION = "_v2_lp" -> results_cam_v2_lp) compared with the normal version-2 images
   (results_cam_v2). Per texture, noise and interpolation: harmonic bias amplitude |a1| (fit of
   b(s) = a1 sin 2 pi s + c (cos 2 pi s - 1) to the mean x bias over the shifts, SS2, 33 px) and geometric mean of the
   median error (SS2, 33 px, and over all settings).
2. Binning test (phaseC_binning_test.py -> binning_test/binning_test.csv): bias of real pairs (RAW data binned with
   the origin moved by 1-3 scene samples, exact shifts 0.25/0.5/0.75 px) and of camera-model pairs; antisymmetric
   part at +-0.25 px, mean and standard error over the five regions.

Usage: python phaseC_followup_tests.py [ROOT] [OUT]   (defaults F:/DIC/phaseC_2026, ROOT/analysis/output_cam_all/tables)
Needs numpy and pandas.
"""
import os
import sys
import numpy as np
import pandas as pd

ROOT = sys.argv[1] if len(sys.argv) > 1 else r"F:/DIC/phaseC_2026"
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, "analysis", "output_cam_all", "tables")
TEX = ["speckle", "DSC_0012", "DSC_0083"]


def gmean(x):
    x = x[(x > 0) & np.isfinite(x)]
    return float(np.exp(np.log(x).mean()))


def amplitude(g):
    s = g["shift"].values
    X = np.c_[np.sin(2 * np.pi * s), np.cos(2 * np.pi * s) - 1]
    c, *_ = np.linalg.lstsq(X, g["bias_x"].values, rcond=None)
    return float(np.hypot(*c))


def aliasing():
    runs = []
    for folder, lab in (("results_cam_v2", "normal"), ("results_cam_v2_lp", "lowpass")):
        d = pd.read_csv(os.path.join(ROOT, folder, "block1.csv"))
        d = d[d.texture.isin(TEX) & d.error.isna()].copy()
        d["images"] = lab
        runs.append(d)
    d = pd.concat(runs)
    sub = d[(d.approach == "SS2") & (d["size"] == 33)]
    a1 = sub.groupby(["texture", "noise", "interp", "images"]).apply(amplitude).rename("a1")
    med = sub.groupby(["texture", "noise", "interp", "images"]).med_abs.apply(lambda x: gmean(x.values)).rename("gm_med_abs")
    t1 = pd.concat([a1, med], axis=1).unstack("images")
    t1.columns = ["%s_%s" % c for c in t1.columns]
    t2 = d.groupby(["texture", "noise", "images"]).med_abs.apply(lambda x: gmean(x.values)).unstack("images")
    t2["ratio_lowpass_normal"] = t2["lowpass"] / t2["normal"]
    return t1.reset_index(), t2.reset_index()


def binning():
    d = pd.read_csv(os.path.join(ROOT, "binning_test", "binning_test.csv"))
    d = d[d["shift"] != 0.5].copy()
    d["a"] = d["bias"] * d["shift"].map({0.25: 1.0, 0.75: -1.0})
    p = d.pivot_table(index=["texture", "interp", "rep", "shift"], columns="kind", values="a").reset_index()
    return p.groupby(["texture", "interp"]).agg(model=("model", "mean"), model_se=("model", "sem"),
                                                 real=("real", "mean"), real_se=("real", "sem")).reset_index()


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    t1, t2 = aliasing()
    t1.to_csv(os.path.join(OUT, "S8_aliasing_bias_SS2_33.csv"), index=False, float_format="%.5g")
    t2.to_csv(os.path.join(OUT, "S8_aliasing_median_error.csv"), index=False, float_format="%.5g")
    tb = binning()
    tb.to_csv(os.path.join(OUT, "S8_binning_bias.csv"), index=False, float_format="%.5g")
    with pd.option_context("display.width", 200):
        print(t1.round(4).to_string(index=False)); print(t2.round(4).to_string(index=False)); print(tb.round(4).to_string(index=False))
