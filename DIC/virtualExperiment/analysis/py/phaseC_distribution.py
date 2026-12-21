# -*- coding: utf-8 -*-
"""
Phase C - shape of the error distribution per run ("signal analysis" of the error maps).

For every run the pointwise errors e = u_DIC - u_ref (x and y component, at the evaluation points stored in the raw npz
files) are described by
  - moments:   skewness Ssk and kurtosis Sku (Gaussian: 0 and 3), as the areal roughness parameters of ISO 25178
  - L-moments: L-skewness tau3 and L-kurtosis tau4 (Gaussian: 0 and 0.1226) - robust, usable for 25 points
  - empirical coverage factors k95, k99 = quantile of |e - mean| / standard deviation (Gaussian: 1.960, 2.576)
  - share of points beyond 3 SD (Gaussian: 0.27 %)
  - Anderson-Darling statistic A2* (modified for estimated mean and SD) - an effect size of non-normality, not a
    p-value (with hundreds of correlated points per run, normality tests reject almost always)
Output: <out>/distribution_block1.csv, distribution_block2.csv (one row per run, joined to the results by run_id).

Usage:  python phaseC_distribution.py <results_dir> <output_dir>
   e.g. python phaseC_distribution.py F:/DIC/phaseC_2026/results_cam F:/DIC/phaseC_2026/analysis/output_cam/data
        python phaseC_distribution.py F:/DIC/phaseC_2026/results     F:/DIC/phaseC_2026/analysis/output/data
Needs numpy only.
"""
import os
import sys
import csv
import math
import numpy as np

RES = sys.argv[1] if len(sys.argv) > 1 else r"F:/DIC/phaseC_2026/results_cam"
OUT = sys.argv[2] if len(sys.argv) > 2 else r"F:/DIC/phaseC_2026/analysis/output_cam/data"
COMP = ("x", "y")


def _norm_cdf(z):
    return 0.5 * (1.0 + np.vectorize(math.erf)(z / math.sqrt(2.0)))


def l_moments(x):
    """Sample L-moments l1, l2 and ratios tau3, tau4 (unbiased probability-weighted moments)."""
    x = np.sort(x)
    n = len(x)
    if n < 4:
        return np.nan, np.nan, np.nan, np.nan
    i = np.arange(1, n + 1)
    b0 = x.mean()
    b1 = np.sum((i - 1) / (n - 1) * x) / n
    b2 = np.sum((i - 1) * (i - 2) / ((n - 1) * (n - 2)) * x) / n
    b3 = np.sum((i - 1) * (i - 2) * (i - 3) / ((n - 1) * (n - 2) * (n - 3)) * x) / n
    l1, l2 = b0, 2 * b1 - b0
    l3 = 6 * b2 - 6 * b1 + b0
    l4 = 20 * b3 - 30 * b2 + 12 * b1 - b0
    if l2 <= 0:
        return l1, l2, np.nan, np.nan
    return l1, l2, l3 / l2, l4 / l2


def anderson_darling(x):
    """A2* for normality with estimated mean and SD (Stephens 1974)."""
    n = len(x)
    sd = x.std(ddof=1)
    if n < 8 or sd <= 0:
        return np.nan
    z = np.sort((x - x.mean()) / sd)
    F = np.clip(_norm_cdf(z), 1e-15, 1 - 1e-15)
    i = np.arange(1, n + 1)
    a2 = -n - np.mean((2 * i - 1) * (np.log(F) + np.log(1 - F[::-1])))
    return a2 * (1 + 0.75 / n + 2.25 / n ** 2)


def describe(e):
    e = e[np.isfinite(e)]
    n = len(e)
    out = dict(n=n)
    if n < 8:
        return out
    m, sd = e.mean(), e.std(ddof=1)
    if sd <= 0:
        return out
    z = (e - m) / sd
    d = np.abs(e - m)
    _, l2, t3, t4 = l_moments(e)
    out.update(sd=sd, Ssk=float(np.mean(z ** 3)), Sku=float(np.mean(z ** 4)), tau3=t3, tau4=t4,
               k95=float(np.quantile(d, 0.95) / sd), k99=float(np.quantile(d, 0.99) / sd),
               frac_3sd=float(np.mean(np.abs(z) > 3)), A2=anderson_darling(e))
    return out


def run_block(block):
    csv_path = os.path.join(RES, "block%d.csv" % block)
    raw_dir = os.path.join(RES, "raw", "block%d" % block)
    with open(csv_path, newline="") as f:
        rows = [r for r in csv.DictReader(f) if not r.get("error")]
    by_pair = {}
    for r in rows:
        by_pair.setdefault(r["pair_id"], []).append(r)
    out_rows = []
    for k, (pid, runs) in enumerate(sorted(by_pair.items())):
        with np.load(os.path.join(raw_dir, pid + ".npz")) as z:
            data = {key: z[key] for key in z.files}
        for r in runs:
            size = r["size"]
            tag = "FF__t" if (r["approach"] == "FF" and ("truthFF__t" + size) in data) else "__t"
            e = data["u__" + r["run_id"]].astype(np.float64) - data["truth" + tag + size].astype(np.float64)
            row = dict(run_id=r["run_id"])
            for c, comp in enumerate(COMP):
                for key, v in describe(e[:, c]).items():
                    row["%s_%s" % (key, comp)] = v
            out_rows.append(row)
        if (k + 1) % 30 == 0:
            print("  block %d: %d / %d pairs" % (block, k + 1, len(by_pair)), flush=True)
    fields = ["run_id"] + ["%s_%s" % (k, c) for c in COMP for k in
                           ("n", "sd", "Ssk", "Sku", "tau3", "tau4", "k95", "k99", "frac_3sd", "A2")]
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "distribution_block%d.csv" % block), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in out_rows:
            w.writerow({k: ("%.6g" % r[k] if isinstance(r.get(k), (float, np.floating)) else r.get(k, ""))
                        for k in fields})
    print("block %d: %d runs written" % (block, len(out_rows)))


if __name__ == "__main__":
    for b in (1, 2):
        run_block(b)
