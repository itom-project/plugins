# -*- coding: utf-8 -*-
"""
DIC Challenge 2.0 star test - DIC runs inside itom (2026 DIC plugin).

Runs subset (affine SS1, quadratic SS2) and full-field (Q4) DIC on the star image sets and writes the displacement
profile along the centre row (1 px spacing, as required by the Challenge guidelines) to CSV. The metrics (spatial
resolution l10, noise floor, MEI, comparison with theory) are computed afterwards with star_analysis.py.

Image sets (SETS below):
  - official DIC Challenge 2.0 sets (download from https://sem.org/dic-challenge, 2D Challenge 2.0):
    Star1 (noise-free, reference + deformed), Star2 (noisy reference, noise floor, deformed), Star5 (like Star2,
    4000 px wide). Put each set in its own folder and enter the file names below (check them after download).
  - synthetic sets from make_synthetic_star.py (synStar1, synStar2: same field, our camera model).
Only the displacement sets are used (the plugin returns displacements; strain sets Star3/4/6 need a strain step).

Settings follow the Challenge guidelines: subset sizes 9 ... 59 px in steps of 10 (plus 17, 33, 65 as in Phase C),
FF element sizes over the same range, zero initial guess (|v| <= 0.5 px), LM, ZNSSD, B3 and B5 interpolation.

Output: <ROOT>/results/star_profiles.csv (long format: set, image, approach, interp, size, x, v, u, conv)
Usage: open in the itom script editor, adapt SETS / CONFIG, run. Runtime: a few minutes per set.
"""
import os
import csv
import time
import numpy as np
from itom import dataObject, filter

ROOT = r"F:\DIC\phaseC_2026\star"
IMG = os.path.join(ROOT, "images")

# name: dict(kind (period law), files {role: path}); roles: ref, def (deformed), noisefloor (optional)
# >>> after downloading the official sets, check the file names and adapt them here <<<
SETS = {
    "synStar1": dict(kind="star1", files=dict(ref="synStar1/ref.npy", deformed="synStar1/def.npy")),
    "synStar2": dict(kind="star1", files=dict(ref="synStar2/ref.npy", deformed="synStar2/def.npy",
                                               noisefloor="synStar2/noisefloor.npy")),
    "synStar1c": dict(kind="star1", files=dict(ref="synStar1c/ref.npy", deformed="synStar1c/def.npy")),
    "synStar2c": dict(kind="star1", files=dict(ref="synStar2c/ref.npy", deformed="synStar2c/def.npy",
                                                noisefloor="synStar2c/noisefloor.npy")),
    "Star1": dict(kind="star1", files=dict(ref="Star1NoNoise/DIC_Challenge_Wave_Reference_NoiseFree.tif", deformed="Star1NoNoise/DIC_Challenge_Wave_Deformed_NoiseFree.tif")),
    "Star2": dict(kind="star1", files=dict(ref="Star2Noise/DIC_Challenge_Wave_Reference_Noisy.tif", deformed="Star2Noise/DIC_Challenge_Wave_Deformed_Noisy.tif",
                                           noisefloor="Star2Noise/DIC_Challenge_Wave_Noisy2.tif")),
    "Star5": dict(kind="star5", files=dict(ref="Star5LargeNoisy/DIC_Challenge_Star_Noise_Ref.tif", deformed="Star5LargeNoisy/DIC_Challenge_Star_Noise_Def.tif",
                                           noisefloor="Star5LargeNoisy/DIC_Challenge_Star_Noise.tif")),
}
RUN_SETS = list(SETS)                      # or e.g. ["Star1", "Star2"]
SIZES_SS = [9, 17, 19, 29, 33, 39, 49, 59, 65]
SIZES_FF = [9, 17, 19, 29, 33, 39, 49, 59, 65]
APPROACHES = ["SS1", "SS2", "FF", "FFh"]          # FFh: FF mesh shifted by half an element (phase test)
INTERP = {"B3": 1, "B5": 2}               # add "BL": 0 for the bilinear reference
MAXITER, THRESHOLD = 100, 1e-4
FF_BAND = 120                              # FF mesh: at least this many px above and below the centre row


# ---------------------------------------------------------------------------------------------------------------- I/O
def load_image(path):
    """float32 image from .npy, .tif/.png (OpenCV, PIL or tifffile, whichever is available)."""
    if path.lower().endswith(".npy"):
        return np.load(path).astype(np.float32)
    for loader in ("cv2", "PIL", "tifffile"):
        try:
            if loader == "cv2":
                import cv2
                a = cv2.imread(path, cv2.IMREAD_UNCHANGED)
                if a is None:
                    continue
            elif loader == "PIL":
                from PIL import Image
                a = np.array(Image.open(path))
            else:
                import tifffile
                a = tifffile.imread(path)
            if a.ndim == 3:
                a = a[..., :3].mean(axis=2)
            return a.astype(np.float32)
        except ImportError:
            continue
    raise RuntimeError("cannot read %s - install opencv-python, pillow or tifffile in itom's Python" % path)


# ---------------------------------------------------------------------------------------------------------------- DIC
def run_ss(ref, dfm, shape, y0, size, shape_order, interp):
    """Subsets centred on every pixel of the centre row; zero start values. shape = (rows, columns) of the images."""
    h = size // 2
    W = shape[1]
    xs = np.arange(h + 2, W - h - 2, dtype=np.float64)
    pos = np.c_[xs, np.full_like(xs, y0), np.full_like(xs, size), np.full_like(xs, size)]
    coeff = dataObject(np.zeros((len(xs), 12), dtype=np.float32))
    cc, status = dataObject(), dataObject()
    filter("DICDisplacement", ref, dfm, dataObject(np.ascontiguousarray(pos)), coeff, cc, maxIter=MAXITER,
           threshold=THRESHOLD, initialGuessType=0, interpolAlgo=interp, optimizer=0, criterion=0,
           shapeOrder=shape_order, status=status)
    c = np.array(coeff, dtype=np.float64)
    return xs, c[:, 1], c[:, 0], (np.array(status).ravel() > 0).astype(int)


def run_ff(ref, dfm, shape, y0, size, interp, half=False):
    """Q4 mesh over a band around the centre row; v along the centre row at every pixel. The mesh keeps a margin of
    at least 3 px to the image border (the plugin rejects cells touching the last row/column).
    half=False: a node row lies on the centre row (Q4 field on an element edge = linear interpolation of the nodes).
    half=True : the mesh is shifted by size//2, the centre row runs through the element interiors; v is interpolated
                linearly between the node rows below and above (Q4 is bilinear) - tests the phase dependence of FF."""
    H, W = shape
    off = size // 2 if half else 0
    m = max(3, int(np.ceil(FF_BAND / size)))
    m = min(m, int((y0 - 3 - off) // size), int((H - 4 - y0 - size + off) // size))
    sy = int(y0) - off - m * size                   # first node row; node row k = m lies at y0 - off
    nx = (W - 6) // size
    sx = (W - nx * size) // 2
    cx = sx + np.arange(nx) * size + size // 2
    cy = sy + np.arange(2 * m) * size + size // 2
    CX, CY = np.meshgrid(cx, cy)
    cells = np.c_[CX.ravel(), CY.ravel(), np.full(CX.size, size), np.full(CX.size, size)].astype(np.float64)
    coeff, cc, status = dataObject(), dataObject(), dataObject()
    filter("DICDisplacementFF", ref, dfm, dataObject(cells), coeff, cc, maxIter=MAXITER, threshold=THRESHOLD,
           initialGuessType=0, cellType=0, interpolAlgo=interp, optimizer=0, criterion=0, status=status)
    nodes = np.array(coeff, dtype=np.float64)       # x, y, u, v per node

    def node_row(yr):
        r = nodes[np.abs(nodes[:, 1] - yr) < 0.25]
        r = r[np.argsort(r[:, 0])]
        if len(r) < 2:
            raise RuntimeError("no node row at y = %g" % yr)
        return r
    row = node_row(y0 - off)
    xs = np.arange(np.ceil(row[0, 0]), np.floor(row[-1, 0]) + 1)
    v = np.interp(xs, row[:, 0], row[:, 3])
    u = np.interp(xs, row[:, 0], row[:, 2])
    if half:
        w = off / float(size)                       # weight of the upper node row
        row2 = node_row(y0 - off + size)
        v = (1 - w) * v + w * np.interp(xs, row2[:, 0], row2[:, 3])
        u = (1 - w) * u + w * np.interp(xs, row2[:, 0], row2[:, 2])
    conv = int(int(np.array(status).ravel()[0]) > 0)
    return xs, v, u, np.full(len(xs), conv)


def main():
    out_dir = os.path.join(ROOT, "results")
    os.makedirs(out_dir, exist_ok=True)
    out_csv = os.path.join(out_dir, "star_profiles.csv")
    done = set()
    if os.path.exists(out_csv):
        with open(out_csv, newline="") as f:
            done = {(r["set"], r["image"], r["approach"], r["interp"], r["size"]) for r in csv.DictReader(f)}
    new = not os.path.exists(out_csv)
    f = open(out_csv, "a", newline="")
    w = csv.writer(f)
    if new:
        w.writerow(["set", "kind", "image", "approach", "interp", "size", "x", "v", "u", "conv"])
    try:
        for name in RUN_SETS:
            cfg = SETS[name]
            imgs = {k: load_image(os.path.join(IMG, p)) for k, p in cfg["files"].items()}
            ref = dataObject(imgs["ref"])
            y0 = float((imgs["ref"].shape[0] - 1) // 2)
            print("%s: %d x %d px, centre row %g" % (name, imgs["ref"].shape[0], imgs["ref"].shape[1], y0))
            for role in [r for r in ("deformed", "noisefloor") if r in imgs]:
                dfm = dataObject(imgs[role])
                for ap in APPROACHES:
                    for iname, ialgo in INTERP.items():
                        for size in (SIZES_FF if ap.startswith("FF") else SIZES_SS):
                            key = (name, role, ap, iname, str(size))
                            if key in done:
                                continue
                            t0 = time.perf_counter()
                            shape = imgs["ref"].shape
                            if ap in ("FF", "FFh"):
                                xs, v, u, conv = run_ff(ref, dfm, shape, y0, size, ialgo, half=(ap == "FFh"))
                            else:
                                xs, v, u, conv = run_ss(ref, dfm, shape, y0, size, 1 if ap == "SS1" else 2, ialgo)
                            for row in zip(xs, v, u, conv):
                                w.writerow([name, cfg["kind"], role, ap, iname, size, "%g" % row[0], "%.6g" % row[1],
                                            "%.6g" % row[2], row[3]])
                            f.flush()
                            print("  %-10s %-3s %s %3d px: %5d points, %.1f s, converged %.0f %%"
                                  % (role, ap, iname, size, len(xs), time.perf_counter() - t0, 100 * np.mean(conv)))
    finally:
        f.close()
    print("profiles written to", out_csv, "- next: python star_analysis.py")


if __name__ == "__main__":
    main()
