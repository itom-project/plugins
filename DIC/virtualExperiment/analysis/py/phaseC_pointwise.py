# -*- coding: utf-8 -*-
"""
Phase C - pointwise decomposition of the DIC errors into a systematic and a random part.

For every image condition (pair factors without the replicate) and every DIC configuration, the five replicates give
five error fields at identical points. Per point:
    systematic error  = mean over the replicates            (e.g. shape-function mismatch, interpolation bias)
    random error      = deviation from that mean            (noise, texture realisation)
Aggregated over the ROI (one row per condition x configuration):
    sys_rms, sys_p95, sys_max  : RMS / 95 % / max of |systematic error vector|
    rand_rms                   : sqrt(mean over points of the replicate variance of e_x + e_y) (ddof = 1)
    tot_rms                    : RMS of |e| over all points and replicates
    sys_mean_x, sys_mean_y     : mean systematic error (= bias averaged over the replicates)
FF runs are evaluated at the element centres (ptsFF / truthFF keys written by phaseC_fix_ff_centres.py or the
corrected driver); node values are not used here.

Additionally the mean (systematic) error maps are written to sysmaps_block<k>.npz (key = condition__config) for
error-map figures.

Usage (plain Python 3 with numpy, no itom needed):
    python phaseC_pointwise.py [results_dir] [output_dir]
defaults: F:/DIC/phaseC_2026/results  and  F:/DIC/phaseC_2026/analysis/output/data
"""
import os
import sys
import csv
from collections import defaultdict
import numpy as np

RES = sys.argv[1] if len(sys.argv) > 1 else r"F:/DIC/phaseC_2026/results"
OUT = sys.argv[2] if len(sys.argv) > 2 else r"F:/DIC/phaseC_2026/analysis/output/data"

PAIR_FACTORS = {1: ["texture", "noise", "shift"], 2: ["texture", "load", "level", "noise"]}
CONFIG_FACTORS = ["approach", "interp", "optimizer", "criterion", "size"]


def condition_id(block, r):
    return "|".join("%s=%s" % (k, r[k]) for k in PAIR_FACTORS[block])


def config_id(r):
    return "_".join(r[k] for k in CONFIG_FACTORS)


def run_block(block):
    csv_path = os.path.join(RES, "block%d.csv" % block)
    raw_dir = os.path.join(RES, "raw", "block%d" % block)
    with open(csv_path, newline="") as f:
        rows = list(csv.DictReader(f))
    # condition x configuration -> list of (pair_id, run_id, size)
    groups = defaultdict(list)
    for r in rows:
        if r["error"]:
            continue
        groups[(condition_id(block, r), config_id(r))].append((r["pair_id"], r["run_id"], r["size"], r))
    cache = {}

    def npz(pid):
        if pid not in cache:
            with np.load(os.path.join(raw_dir, pid + ".npz")) as z:
                cache[pid] = {k: z[k] for k in z.files}
        return cache[pid]

    out_rows, maps = [], {}
    for (cond, cfg), runs in sorted(groups.items()):
        errs, pts = [], None
        for pid, rid, size, r in runs:
            z = npz(pid)
            u = z["u__" + rid].astype(np.float64)
            tag = "FF__t" if (r["approach"] == "FF" and ("ptsFF__t" + size) in z) else "__t"
            t = z["truth" + tag + size].astype(np.float64)
            p = z["pts" + tag + size]
            if pts is None:
                pts = p
            elif not np.array_equal(pts, p):
                raise RuntimeError("points differ between replicates: %s %s" % (cond, cfg))
            errs.append(u - t)
        E = np.stack(errs)                       # replicates x points x 2
        m = E.mean(axis=0)                       # systematic
        am = np.hypot(m[:, 0], m[:, 1])
        nrep = E.shape[0]
        var = E.var(axis=0, ddof=1).sum(axis=1) if nrep > 1 else np.full(len(m), np.nan)
        a = np.hypot(E[..., 0], E[..., 1])
        r0 = runs[0][3]
        row = {k: r0[k] for k in PAIR_FACTORS[block] + CONFIG_FACTORS}
        row.update(block=block, condition=cond, config=cfg, n_rep=nrep, n_pts=len(m),
                   sys_rms=np.sqrt(np.nanmean(am ** 2)), sys_p95=np.nanpercentile(am, 95), sys_max=np.nanmax(am),
                   sys_mean_x=np.nanmean(m[:, 0]), sys_mean_y=np.nanmean(m[:, 1]),
                   rand_rms=np.sqrt(np.nanmean(var)), tot_rms=np.sqrt(np.nanmean(a ** 2)))
        out_rows.append(row)
        maps[cond + "__" + cfg] = np.c_[pts, m].astype(np.float32)    # x, y, sys_x, sys_y
    os.makedirs(OUT, exist_ok=True)
    fields = list(out_rows[0].keys())
    with open(os.path.join(OUT, "pointwise_decomp_block%d.csv" % block), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in out_rows:
            w.writerow({k: ("%.6g" % v if isinstance(v, (float, np.floating)) else v) for k, v in r.items()})
    np.savez_compressed(os.path.join(OUT, "sysmaps_block%d.npz" % block), **maps)
    print("block %d: %d condition x configuration cells written" % (block, len(out_rows)))


if __name__ == "__main__":
    for b in (1, 2):
        run_block(b)
