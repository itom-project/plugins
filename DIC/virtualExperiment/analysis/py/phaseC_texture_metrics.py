# -*- coding: utf-8 -*-
"""
Phase C - texture quality metrics of the reference images (covariates for the analysis).

The reference images are regenerated exactly as in phaseC_driver.py (same seeds, same functions - the driver is
imported, its itom import is optional). The beam photos (*.idc, itom pickle) are read without itom.

Per realisation (block, texture, replicate) and subset / cell size:
    mig          mean intensity gradient over the ROI (Pan et al. 2010), central differences
    grey_sd      grey-value standard deviation in the ROI (contrast)
    sssig_x/_y   sum of squared subset intensity gradients (Pan et al. 2008), mean over the cells of the grid
    pred_sd_x/_y predicted random error for noise sigma = 2 in both images:
                 sigma_u = sqrt(2) * sigma / sqrt(SSSIG)   (SSD / Gauss-Newton, translation only)
    snr          mig / sigma for sigma = 2
Output: texture_metrics.csv in the output directory.

Usage:  python phaseC_texture_metrics.py [driver_dir] [image_dir] [output_dir] [camera_images_dir]
defaults: F:/DIC/phaseC_2026  F:/DIC/Statistics/Images_Beam  F:/DIC/phaseC_2026/analysis/output/data
For the camera-model run give the camera image folder as 4th argument (reference images are read from there):
  python phaseC_texture_metrics.py F:/DIC/phaseC_2026 F:/DIC/Statistics/Images_Beam F:/DIC/phaseC_2026/analysis/output_cam/data F:/DIC/phaseC_2026/camera_images
"""
import os
import sys
import csv
import pickle
import numpy as np

DRIVER_DIR = sys.argv[1] if len(sys.argv) > 1 else r"F:/DIC/phaseC_2026"
IMG_DIR = sys.argv[2] if len(sys.argv) > 2 else r"F:/DIC/Statistics/Images_Beam"
OUT = sys.argv[3] if len(sys.argv) > 3 else r"F:/DIC/phaseC_2026/analysis/output/data"
CAM = sys.argv[4] if len(sys.argv) > 4 else None
SIGMA = 2.0
# textures to process: default the driver list; for the merged data set (phaseC_merge_runs.py) set
# PHASEC_TEXTURES=speckle,DSC_0012,DSC_0083,beam_nat,beam_led and pass camera_images_all as camera_images_dir
TEXTURES_ENV = os.environ.get("PHASEC_TEXTURES", "")

sys.path.insert(0, DRIVER_DIR)
import phaseC_driver as drv      # noqa: E402  (itom import inside is optional)


class _DataObjectStub:
    """Minimal stand-in for itom.dataObject during unpickling: keeps constructor args and state."""
    def __init__(self, *args):
        self.args = args

    def __setstate__(self, state):
        self.state = state


class _Unpickler(pickle.Unpickler):
    def find_class(self, module, name):
        if module == "itom" and name == "dataObject":
            return _DataObjectStub
        return super().find_class(module, name)


def _bytes(x):
    if isinstance(x, (bytes, bytearray)):
        return [bytes(x)]
    if isinstance(x, (tuple, list)):
        return [b for y in x for b in _bytes(y)]
    return []


def read_idc_image(path):
    """First dataObject of an itom .idc file as numpy array (2D, row-major)."""
    with open(path, "rb") as f:
        d = _Unpickler(f).load()
    obj = list(d.values())[0]
    shape, dtype = list(obj.args[0]), obj.args[1]
    buf = b"".join(_bytes(obj.state))
    n = int(np.prod(shape))
    return np.frombuffer(buf, dtype=np.dtype(dtype))[:n].reshape(shape).astype(np.float64)


def _photo(name):
    if name not in drv._photos:
        drv._photos[name] = read_idc_image(os.path.join(IMG_DIR, name + "_rec.idc"))
    return drv._photos[name]


drv.photo = _photo     # replace the itom loader
TEXTURES = TEXTURES_ENV.split(",") if TEXTURES_ENV else list(drv.TEXTURES)


def metrics(img, size, sigma=SIGMA):
    fy, fx = np.gradient(img.astype(np.float64))
    h = drv.ROI // 2
    c = drv.N // 2
    roi = (slice(c - h, c + h + 1), slice(c - h, c + h + 1))
    mig = np.mean(np.hypot(fx[roi], fy[roi]))
    n, centres = drv.grid(size)
    hs = size // 2
    sx, sy = [], []
    for cx, cy in centres.astype(int):
        sl = (slice(cy - hs, cy + hs + 1), slice(cx - hs, cx + hs + 1))
        sx.append(np.sum(fx[sl] ** 2))
        sy.append(np.sum(fy[sl] ** 2))
    sx, sy = np.mean(sx), np.mean(sy)
    return dict(mig=mig, grey_sd=img[roi].std(), sssig_x=sx, sssig_y=sy,
                pred_sd_x=np.sqrt(2) * sigma / np.sqrt(sx), pred_sd_y=np.sqrt(2) * sigma / np.sqrt(sy),
                snr=mig / sigma, sigma=sigma)


def main():
    rows = []
    for block in (1, 2):
        sizes = sorted(set(drv.DESIGN[block]["config"]["size"]))
        for tex in TEXTURES:
            for rep in range(drv.REPLICATES):
                if CAM:
                    img = np.load(os.path.join(CAM, "b%d" % block, "%s_r%d_ref.npy" % (tex, rep))).astype(np.float64)
                else:
                    img = drv.reference_image(block, tex, rep)
                for s in sizes:
                    r = dict(block=block, texture=tex, rep=rep, size=s)
                    # camera run: heteroscedastic noise, sigma at the mean grey value of the ROI (noise level 2)
                    sig = float(np.sqrt(1.0 + 0.029 * img[96:416, 96:416].mean())) if CAM else SIGMA
                    r.update(metrics(img, s, sig))
                    rows.append(r)
        print("block %d done" % block)
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "texture_metrics.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow({k: ("%.6g" % v if isinstance(v, (float, np.floating)) else v) for k, v in r.items()})
    print("texture_metrics.csv: %d rows" % len(rows))


if __name__ == "__main__":
    main()
