# -*- coding: utf-8 -*-
"""
Phase C - repair of the full-field (FF) centre errors in the existing results (run once, inside itom).

Bug in the first driver version: the FF value at a cell centre (mean of the four Q4 nodes) belongs to the element
centre, which lies half a pixel away (in x and y) from the SS subset centre, because the FF nodes sit on the first pixel
of each cell. The reference displacement was evaluated at the SS centre, so FF errors contained an artificial
0.5 px x displacement gradient (UT, level 0.02: bias 0.010 px). Rigid shifts (block 1) are not affected numerically.

This script recomputes, for every FF run, the centre values from the stored nodes (raw npz), evaluates the exact
reference at the true element centres and replaces the per-run error statistics in block<k>.csv. Timing, iterations,
convergence and node statistics are unchanged. The original CSV is kept as block<k>_v1.csv. The npz files get the
keys ptsFF__t<size> and truthFF__t<size>.

Usage: open in the itom script editor and run (phaseC_driver.py must be in the same folder).
"""
import os
import sys
import csv
import numpy as np

ROOT = r"F:\DIC\phaseC_2026"
sys.path.insert(0, ROOT)
import phaseC_driver as drv     # noqa: E402

STAT_FIELDS = ["n_pts", "bias_x", "bias_y", "sd_x", "sd_y", "rmse", "med_abs", "p95_abs", "max_abs",
               "frac_gt_0p1", "frac_gt_0p5", "frac_nan"]


def gen_params(block, r):
    if block == 1:
        return 0, [float(r["shift"]), 0.0], {}
    return drv.LOADS[r["load"]], [0.0], dict(drv.gen_kwargs(r["load"], float(r["level"])))


def fix_block(block):
    res_dir = os.path.join(ROOT, "results")
    csv_path = os.path.join(res_dir, "block%d.csv" % block)
    backup = os.path.join(res_dir, "block%d_v1.csv" % block)
    if not os.path.exists(backup):
        with open(csv_path, newline="") as f, open(backup, "w", newline="") as g:
            g.write(f.read())
    with open(backup, newline="") as f:
        rows = list(csv.DictReader(f))
    by_pair = {}
    for i, r in enumerate(rows):
        if r["approach"] == "FF" and not r["error"]:
            by_pair.setdefault(r["pair_id"], []).append(i)
    before, after = [], []
    for k, (pid, idx) in enumerate(sorted(by_pair.items())):
        npz_path = os.path.join(res_dir, "raw", "block%d" % block, pid + ".npz")
        raw = dict(np.load(npz_path))
        gen = gen_params(block, rows[idx[0]])
        truths = {}
        for i in idx:
            r = rows[i]
            size = int(r["size"])
            n = drv.grid(size)[0]
            nodes = raw["nodes__" + r["run_id"]].astype(np.float64)
            uc, centres = drv.ff_cell_centres(nodes, n)
            tag = "ptsFF__t%d" % size
            if tag not in truths:
                truths[tag] = drv.truth(centres, *gen)
                raw[tag] = centres.astype(np.float32)
                raw[tag.replace("pts", "truth")] = truths[tag].astype(np.float32)
            st = drv.stats(uc - truths[tag])
            before.append(float(r["med_abs"]))
            for f in STAT_FIELDS:
                r[f] = drv.fmt(st.get(f))
            after.append(st["med_abs"])
            raw["u__" + r["run_id"]] = uc.astype(np.float32)
        np.savez_compressed(npz_path, **raw)
        if (k + 1) % 20 == 0:
            print("  block %d: %d / %d pairs" % (block, k + 1, len(by_pair)))
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=drv.RESULT_FIELDS)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in drv.RESULT_FIELDS})
    print("block %d: %d FF runs repaired; median of med_abs %.5f -> %.5f px"
          % (block, len(before), np.median(before), np.median(after)))


for b in (1, 2):
    fix_block(b)
print("done - re-run analysis/py/phaseC_pointwise.py and the R scripts")
