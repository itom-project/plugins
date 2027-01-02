# -*- coding: utf-8 -*-
"""
Phase C, version 2 - binning test: verification of the camera model on the real concrete textures.

An exact sub-pixel shift without any interpolation is obtained from the RAW data by binning 4 x 4 scene samples into one
image pixel and moving the binning origin by one (two, three) samples: real image pairs with a shift of exactly
-0.25 (-0.5, -0.75) px and real texture. The camera model renders the same pairs from the scene at 2 samples per
pixel (as in the main experiment), so that the scene has to be interpolated at the shifted positions. If the model is
adequate, its images and the DIC bias agree with those of the real pairs.

  1) make (plain Python with numpy, scipy, rawpy):   python phaseC_binning_test.py make [root]
     -> <root>/binning_test/<texture>_r<rep>_<real|model>_<ref|s1|s2|s3>.npy (8-bit, 256 x 256 px)
  2) DIC (in itom): open this file in the itom script editor and run it
     -> <root>/binning_test/binning_test.csv (mean bias in x per pair, region and interpolation; SS2, 33 px, LM, ZNSSD)
"""
import os
import sys
import numpy as np

ROOT = r"F:/DIC/phaseC_2026"
if len(sys.argv) > 2:
    ROOT = sys.argv[2]
OUT = os.path.join(ROOT, "binning_test")
NT, MARGIN, K = 256, 8, 4            # image size (px), margin (px), samples per image pixel of the real pairs
SHIFTS = [1, 2, 3]                   # binning origin moved by 1..3 samples -> u = -0.25, -0.5, -0.75 px
ROI_T, SIZE, STEP = 150, 33, 11      # DIC: centred ROI, subset size, grid step (px)
INTERP = {"BL": 0, "B3": 1, "B5": 2, "B7": 3}


def bin_(a, k):
    h, w = a.shape[0] // k * k, a.shape[1] // k * k
    return a[:h, :w].reshape(h // k, k, w // k, k).mean(axis=(1, 3))


def make():
    sys.path.insert(0, ROOT)
    sys.path.insert(0, os.path.join(ROOT, "star"))
    import phaseC_textures_v2 as tv2
    import camera_model as cm
    os.makedirs(OUT, exist_ok=True)
    q = lambda a: np.clip(np.round(a), 0, 255).astype(np.float32)
    n_s = (NT + 2 * MARGIN) * K                                     # samples of one real image
    for texture in ("DSC_0012", "DSC_0083"):
        for rep, (fname, cy, cx) in enumerate(tv2.REGIONS[texture]):
            a = tv2._samples(fname, tv2.MODE[texture])
            y0, x0 = 2 * cy - n_s // 2, 2 * cx - n_s // 2            # same centre as in the main experiment,
            y0 = int(np.clip(y0, 0, a.shape[0] - n_s))               # moved inside the photo where necessary
            x0 = int(np.clip(x0, 0, a.shape[1] - n_s - max(SHIFTS)))
            src = a[y0:y0 + n_s, x0:x0 + n_s + max(SHIFTS)]
            ref_real = bin_(src[:, :n_s], K)
            c, h = ref_real.shape[0] // 2, ROI_T // 2
            gain = tv2.TARGET_MEAN[texture] / ref_real[c - h:c + h, c - h:c + h].mean()
            src = gain * src
            base = os.path.join(OUT, "%s_r%d" % (texture, rep))
            crop = lambda img: img[MARGIN:MARGIN + NT, MARGIN:MARGIN + NT]
            np.save(base + "_real_ref.npy", q(crop(bin_(src[:, :n_s], K))))
            for s in SHIFTS:
                np.save(base + "_real_s%d.npy" % s, q(crop(bin_(src[:, s:s + n_s], K))))
            # camera model from the scene at 2 samples per pixel (block mean of 2 x 2 real samples)
            scene = cm.scene_from_image(bin_(src[:, :n_s], K // 2), 2, margin=MARGIN)
            np.save(base + "_model_ref.npy", q(cm.render(scene, None, 4)))
            for s in SHIFTS:
                u = -s / K
                img = cm.render(scene, lambda X, Y, u=u: (np.full_like(X, u), np.zeros_like(X)), 4)
                np.save(base + "_model_s%d.npy" % s, q(img))
            d = [np.abs(np.load(base + "_model_s%d.npy" % s) - np.load(base + "_real_s%d.npy" % s))[40:-40, 40:-40].mean()
                 for s in SHIFTS]
            print("%s r%d: mean |model - real| = %s grey values" % (texture, rep, np.round(d, 2)), flush=True)


def dic():
    import csv
    from itom import dataObject, filter
    n = (ROI_T - SIZE) // STEP + 1
    c0 = NT // 2 - (n - 1) * STEP // 2
    cc = c0 + np.arange(n) * STEP
    CX, CY = np.meshgrid(cc, cc)
    cells = dataObject(np.ascontiguousarray(np.c_[CX.ravel(), CY.ravel(), np.full((n * n, 2), SIZE)], dtype=np.float64))
    rows = []
    for texture in ("DSC_0012", "DSC_0083"):
        for rep in range(5):
            for kind in ("real", "model"):
                base = os.path.join(OUT, "%s_r%d_%s" % (texture, rep, kind))
                ref = dataObject(np.load(base + "_ref.npy"))
                for s in SHIFTS:
                    dfm = dataObject(np.load(base + "_s%d.npy" % s))
                    for name, code in INTERP.items():
                        coeff, ccor, status = dataObject(), dataObject(), dataObject()
                        filter("DICDisplacement", ref, dfm, cells, coeff, ccor, status=status, shapeOrder=2,
                               maxIter=100, threshold=1e-4, initialGuessType=4, interpolAlgo=code, optimizer=0,
                               criterion=0)
                        u = np.array(coeff, dtype=np.float64)[:, 0]
                        e = u - (-s / K)
                        rows.append(dict(texture=texture, rep=rep, kind=kind, shift=s / K, interp=name,
                                         bias=np.nanmean(e), sd=np.nanstd(e), n=int(np.isfinite(e).sum())))
                print(texture, rep, kind, "done")
    with open(os.path.join(OUT, "binning_test.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("written", os.path.join(OUT, "binning_test.csv"))


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "make":
        make()
    else:
        dic()
