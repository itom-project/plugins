# -*- coding: utf-8 -*-
"""
DIC Challenge 2.0 star test - metrics (plain Python: numpy, matplotlib optional).

Reads results/star_profiles.csv (star_run_itom.py) and computes, per set x approach x interpolation x size, following
Reu et al. (2022), Exp. Mech. 62:639-654:
  - amplitude ratio r(lambda) = v / A along the centre row (A = 0.5 px; sign detected from the long periods)
  - spatial resolution l10 = period at which the 12th-order polynomial fit of r(lambda) drops below 0.9
  - measurement resolution n = standard deviation of v along the centre row of the noise-floor analysis
  - Metrological Efficiency Indicator MEI = n * l10 (displacement)
  - l10_dev: longest period at which |v/A - 1| > 10 % (bias criterion; differs from l10 when the amplitude overshoots,
    which the L2 projection onto Q4 elements predicts for full-field DIC)
  - theory ("perfect carrier", Challenge appendix): projection of the cosine onto the kinematic basis of the subset
    (affine: 1, y; quadratic: 1, y, y^2 - Savitzky-Golay filter) and, for full-field Q4, the L2 projection onto
    piecewise-linear functions with a node on the centre row.
Outputs (results/): star_metrics.csv, star_ratio_<set>_<interp>.png, star_tradeoff.png, star_l10_vs_theory.png

Usage: python star_analysis.py [results_dir]    (default F:/DIC/phaseC_2026/star/results)
"""
import os
import sys
import csv
from collections import defaultdict
import numpy as np

RES = sys.argv[1] if len(sys.argv) > 1 else r"F:/DIC/phaseC_2026/star/results"
A = 0.5
EDGE = 0.02          # fraction of the row ignored at both ends
POLY_DEG = 12
CUT = 0.9            # 10 % attenuation


def period(x0, kind):
    x = np.asarray(x0, dtype=np.float64) + 1.0
    if kind in ("star5", "star6"):
        return 10.0 + 290.0 / 4000.0 * (x - 1.0)
    return 10.0 + 140.0 / 2000.0 * x


# ---------------------------------------------------------------------------------------------------- theory
def theory_ratio_subset(lam, size, order):
    """Value at the subset centre of the least-squares fit of cos(2 pi y / lam) with a polynomial of `order` in y."""
    h = size // 2
    y = np.arange(-h, h + 1, dtype=np.float64)
    B = np.vander(y, order + 1, increasing=True)
    P = np.linalg.pinv(B)[0]                      # row giving the constant coefficient
    return np.array([P @ np.cos(2 * np.pi * y / l) for l in np.atleast_1d(lam)])


def theory_ratio_q4(lam, size, m=6, half=False):
    """L2 projection of cos(2 pi y / lam) onto piecewise-linear hat functions (node spacing = size), evaluated at
    y = 0 (the centre row); pixel sums over +-m elements.
    half=False: a node lies on y = 0. half=True: nodes at -size//2 + k*size (mesh shifted by half an element, as
    FFh in star_run_itom.py); the value at y = 0 is the linear interpolation between the two neighbouring nodes."""
    off = size // 2 if half else 0
    y = np.arange(-m * size - off, m * size + size, dtype=np.float64)
    nodes = np.arange(-m, m + 2) * size - off
    Phi = np.clip(1.0 - np.abs(y[:, None] - nodes[None, :]) / size, 0.0, None)   # pixels x nodes
    M = Phi.T @ Phi
    phi0 = np.clip(1.0 - np.abs(0.0 - nodes) / size, 0.0, None)                  # hat functions at y = 0
    out = []
    for l in np.atleast_1d(lam):
        c = np.linalg.solve(M, Phi.T @ np.cos(2 * np.pi * y / l))
        out.append(phi0 @ c)
    return np.array(out)


def theory_ratio(lam, approach, size):
    if approach == "SS1":
        return theory_ratio_subset(lam, size, 1)
    if approach == "SS2":
        return theory_ratio_subset(lam, size, 2)
    return theory_ratio_q4(lam, size, half=(approach == "FFh"))


def l10_from_curve(lam, r, deviation=False):
    """Largest period at which the (fitted) ratio falls below CUT, scanning from long to short periods.
    NaN if l10 lies outside the period range of the image (below the shortest or above the longest period)."""
    order = np.argsort(lam)[::-1]
    lam, r = lam[order], r[order]
    below = np.where(np.abs(r - 1.0) > 1.0 - CUT)[0] if deviation else np.where(r < CUT)[0]
    if len(below) == 0:
        return np.nan            # l10 shorter than the shortest period
    i = below[0]
    if i == 0:
        return np.nan            # l10 longer than the longest period
    # linear interpolation between i-1 (above) and i (below)
    if deviation:
        t = 1.0 + np.sign(r[i] - 1.0) * (1.0 - CUT)
        return lam[i - 1] + (t - r[i - 1]) * (lam[i] - lam[i - 1]) / (r[i] - r[i - 1])
    return lam[i - 1] + (CUT - r[i - 1]) * (lam[i] - lam[i - 1]) / (r[i] - r[i - 1])


# ---------------------------------------------------------------------------------------------------- main
def main():
    with open(os.path.join(RES, "star_profiles.csv"), newline="") as f:
        rows = list(csv.DictReader(f))
    prof = defaultdict(lambda: ([], []))
    kinds = {}
    for r in rows:
        key = (r["set"], r["image"], r["approach"], r["interp"], int(r["size"]))
        prof[key][0].append(float(r["x"]))
        prof[key][1].append(float(r["v"]))
        kinds[r["set"]] = r["kind"]

    metrics, curves = [], {}
    for key in sorted(k for k in prof if k[1] == "deformed"):
        s, _, ap, ip, size = key
        x, v = np.array(prof[key][0]), np.array(prof[key][1])
        n_edge = int(EDGE * len(x))
        x, v = x[n_edge:len(x) - n_edge], v[n_edge:len(v) - n_edge]
        lam = period(x, kinds[s])
        long = lam > lam.min() + 0.8 * (lam.max() - lam.min())
        sign = 1.0 if np.median(v[long]) >= 0 else -1.0
        ratio = sign * v / A
        poly = np.polynomial.Polynomial.fit(lam, ratio, POLY_DEG)
        lam_f = np.linspace(lam.min(), lam.max(), 4000)
        l10 = l10_from_curve(lam_f, poly(lam_f))
        th = theory_ratio(lam_f, ap, size)
        l10_th = l10_from_curve(lam_f, th)
        # bias criterion: longest period at which |v/A - 1| exceeds 10 % (differs from l10 when the amplitude
        # overshoots, as for the L2 projection onto Q4 elements)
        l10_dev = l10_from_curve(lam_f, poly(lam_f), deviation=True)
        l10_dev_th = l10_from_curve(lam_f, th, deviation=True)
        nkey = (s, "noisefloor", ap, ip, size)
        n = np.nan
        if nkey in prof:
            xn, vn = np.array(prof[nkey][0]), np.array(prof[nkey][1])
            ne = int(EDGE * len(xn))
            n = float(np.std(vn[ne:len(vn) - ne], ddof=1))
        rng_note = "" if np.isfinite(l10) else ("below range" if poly(lam_f).min() >= CUT else "above range")
        metrics.append(dict(set=s, approach=ap, interp=ip, size=size, l10=l10, l10_theory=l10_th, l10_note=rng_note,
                            l10_dev=l10_dev, l10_dev_theory=l10_dev_th,
                            noise_floor=n,
                            MEI=n * l10 if np.isfinite(n) else np.nan,
                            amp_ratio_long=float(np.median(ratio[long])), sign=int(sign)))
        curves[key] = (lam, ratio, lam_f, poly(lam_f))

    with open(os.path.join(RES, "star_metrics.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(metrics[0].keys()))
        w.writeheader()
        for m in metrics:
            w.writerow({k: ("%.5g" % v if isinstance(v, float) else v) for k, v in m.items()})
    print("%-9s %-4s %-3s %4s %8s %8s %10s %8s" % ("set", "appr", "int", "size", "l10", "theory", "noise", "MEI"))
    for m in metrics:
        print("%-9s %-4s %-3s %4d %8.1f %8.1f %10.4f %8.3f" % (m["set"], m["approach"], m["interp"], m["size"], m["l10"],
                                                                m["l10_theory"], m["noise_floor"], m["MEI"]))
    # MEI per set x approach x interp: mean of the three lowest values (Challenge rule)
    best = defaultdict(list)
    for m in metrics:
        if np.isfinite(m["MEI"]):
            best[(m["set"], m["approach"], m["interp"])].append(m["MEI"])
    if best:
        print("\nMEI (mean of the three lowest values over the sizes):")
        for k, v in sorted(best.items()):
            print("  %-9s %-4s %-3s %.3f" % (k + (np.mean(sorted(v)[:3]),)))

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not available - figures skipped")
        return
    pal = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647", "#444444"]
    labels = {"SS1": "subset affine", "SS2": "subset quadratic", "FF": "full-field Q4 (node on peak)",
              "FFh": "full-field Q4 (mesh shifted 1/2 element)"}
    for s in sorted({k[0] for k in curves}):
        for ip in sorted({k[3] for k in curves if k[0] == s}):
            aps = [a for a in ["SS1", "SS2", "FF", "FFh"] if any(k[0] == s and k[2] == a for k in curves)]
            fig, axes = plt.subplots(1, len(aps), figsize=(4.4 * len(aps), 4), sharey=True, squeeze=False)
            axes = axes[0]
            for ax, ap in zip(axes, aps):
                sizes = sorted({k[4] for k in curves if k[0] == s and k[2] == ap and k[3] == ip})
                for c, size in zip(pal, sizes):
                    lam, ratio, lam_f, fit = curves[(s, "deformed", ap, ip, size)]
                    ax.plot(lam, ratio, ".", ms=1, color=c, alpha=0.25)
                    ax.plot(lam_f, fit, "-", color=c, lw=1.2, label="%d px" % size)
                    ax.plot(lam_f, theory_ratio(lam_f, ap, size), "--", color=c, lw=0.8)
                ax.axhline(CUT, color="#999999", lw=0.6, ls=":")
                ax.set_title("%s - %s" % (labels[ap], ip), fontsize=9, loc="left")
                ax.set_xlabel("period (px)")
                ax.set_ylim(-0.2, 1.4)
            axes[0].set_ylabel("amplitude ratio v / A")
            axes[-1].legend(fontsize=7, frameon=False, ncol=2)
            fig.suptitle("%s: measured (solid: 12th-order fit, dots: data) and theory (dashed)" % s, fontsize=10)
            fig.tight_layout()
            fig.savefig(os.path.join(RES, "star_ratio_%s_%s.png" % (s, ip)), dpi=160)
            plt.close(fig)
    ms = [m for m in metrics if np.isfinite(m["MEI"])]
    if ms:
        fig, ax = plt.subplots(figsize=(6, 4.5))
        groups = sorted({(m["set"], m["approach"], m["interp"]) for m in ms})
        for c, g in zip(pal * 3, groups):
            d = sorted([m for m in ms if (m["set"], m["approach"], m["interp"]) == g], key=lambda m: m["size"])
            ax.plot([m["l10"] for m in d], [m["noise_floor"] for m in d], "o-", color=c, ms=3, lw=1,
                    label="%s %s %s" % g)
        ax.set_xscale("log"); ax.set_yscale("log")
        ax.set_xlabel("spatial resolution l10 (px)"); ax.set_ylabel("noise floor n (px)")
        ax.set_title("Resolution trade-off (lines of constant MEI are hyperbolas)", fontsize=9, loc="left")
        ax.legend(fontsize=6, frameon=False)
        fig.tight_layout(); fig.savefig(os.path.join(RES, "star_tradeoff.png"), dpi=160); plt.close(fig)
    fig, ax = plt.subplots(figsize=(5, 4.5))
    for c, ap in zip(pal, ["SS1", "SS2", "FF", "FFh"]):
        d = [m for m in metrics if m["approach"] == ap]
        ax.plot([m["l10_theory"] for m in d], [m["l10"] for m in d], "o", color=c, ms=3, label=labels[ap])
    lim = [0, max(150, np.nanmax([m["l10"] for m in metrics]) * 1.05)]
    ax.plot(lim, lim, "--", color="#999999", lw=0.8)
    ax.set_xlabel("l10 theory (px)"); ax.set_ylabel("l10 measured (px)"); ax.legend(fontsize=7, frameon=False)
    fig.tight_layout(); fig.savefig(os.path.join(RES, "star_l10_vs_theory.png"), dpi=160); plt.close(fig)
    print("figures written to", RES)


if __name__ == "__main__":
    main()
