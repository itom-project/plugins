# -*- coding: utf-8 -*-
"""
Phase C - texture properties for table S1 of the supplementary material (five textures of the merged data set).

For each reference image of block 2 (camera_images_all/b2/<texture>_r<rep>_ref.npy, region of interest 330 x 330 px
in the centre): mean grey level, RMS contrast (standard deviation / mean), Michelson contrast (1st and 99th
percentile), mean intensity gradient (MIG) and feature size = full width at half maximum of the autocorrelation in x
and y. The feature size is given twice: of the image as it is ("raw"; dominated by the illumination variation on the
new photos) and after removing the large-scale illumination variation (image minus Gaussian blur, sigma 16 px).
Mean and standard deviation over the five realisations.

Usage: python phaseC_texture_table.py [camera_images_all] [output.csv]     (needs numpy, scipy, pandas)
"""
import os
import sys
import numpy as np
import pandas as pd
from scipy.ndimage import gaussian_filter

CAM = sys.argv[1] if len(sys.argv) > 1 else r"F:/DIC/phaseC_2026/camera_images_all"
OUT = sys.argv[2] if len(sys.argv) > 2 else r"F:/DIC/phaseC_2026/analysis/output_cam_all/tables/S1_texture_table.csv"
TEX = {"speckle": "S", "DSC_0012": "C1", "DSC_0083": "C2", "beam_nat": "C3", "beam_led": "C4"}
ROI, SIGMA_HP = 330, 16.0


def fwhm(a):
    a = a - a.mean()
    F = np.fft.fft2(a, s=(2 * a.shape[0], 2 * a.shape[1]))
    ac = np.fft.ifft2(np.abs(F) ** 2).real
    ac /= ac[0, 0]

    def width(p):
        i = int(np.argmax(p < 0.5))
        return np.nan if i == 0 else 2 * (i - 1 + (p[i - 1] - 0.5) / (p[i - 1] - p[i]))
    return width(ac[0, :]), width(ac[:, 0])


def metrics(img):
    c, h = img.shape[0] // 2, ROI // 2
    a = img[c - h:c + h, c - h:c + h].astype(np.float64)
    gy, gx = np.gradient(a)
    p1, p99 = np.percentile(a, [1, 99])
    fx, fy = fwhm(a)
    hx, hy = fwhm(a - gaussian_filter(a, SIGMA_HP))
    return dict(mean=a.mean(), rms_contrast=a.std() / a.mean(), michelson=(p99 - p1) / (p99 + p1),
                mig=np.mean(np.hypot(gx, gy)), feature_x_raw=fx, feature_y_raw=fy, feature_x=hx, feature_y=hy)


if __name__ == "__main__":
    rows = []
    for key, lab in TEX.items():
        for rep in range(5):
            f = os.path.join(CAM, "b2", "%s_r%d_ref.npy" % (key, rep))
            if os.path.exists(f):
                rows.append(dict(texture=lab, key=key, rep=rep, **metrics(np.load(f))))
    d = pd.DataFrame(rows)
    t = d.drop(columns=["key", "rep"]).groupby("texture").agg(["mean", "std"])
    t.columns = ["%s_%s" % c for c in t.columns]
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    t.reset_index().to_csv(OUT, index=False, float_format="%.4g")
    print(t.round(3).T.to_string())
