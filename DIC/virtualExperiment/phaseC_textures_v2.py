# -*- coding: utf-8 -*-
"""
Phase C, version 2 (revision after co-author review, Jan 2027): independent concrete texture realisations.

The first version drew the five realisations of each concrete texture as random windows from one photograph each;
their regions of interest overlapped (up to 99 %). Here every realisation is a fixed, disjoint region:

  DSC_0012 key -> C1, concrete under blue LED light: one region per beam, five different beams of the 2021 test series
                  (Nikon D5500, 60 mm, f/5), RAW Bayer data combined into 2 x 2 super-pixels (no demosaicing);
                  scene sample = super-pixel, image pixel = 2 x 2 super-pixels (4 x 4 sensor pixels), as in version 1.
  DSC_0083 key -> C2, concrete under room light: five disjoint regions on the central part of a cylinder
                  (compression test, DSC_4260); the RAW data are demosaiced (linear, no white balance, no gamma) and
                  the luminance is used; scene sample = sensor pixel, image pixel = 2 x 2 sensor pixels.
                  (The camera has larger pixels; this gives feature sizes and contrast similar to C2 of version 1.)

The texture keys "DSC_0012" / "DSC_0083" are kept so that the analysis scripts run unchanged; they now stand for C1/C2.
Each region is scaled to a common mean grey level of its ROI (C1 104, C2 64, as in version 1).

scene_source(texture, rep, lowpass=False) -> (array of (N + 2*MARGIN) * 2 samples, 2 samples per image pixel, info)
    lowpass=True removes all spatial frequencies above the Nyquist frequency of the image pixels (0.5 cycle/px)
    with a sharp cut-off before the deformation (aliasing test, version "_v2_lp")
ref_image(texture, rep)    -> 512 x 512 image (2 x 2 block mean of the scene samples) for the spline generator run
"""
import os
import numpy as np

PHOTO_DIR = os.environ.get("PHASEC_PHOTO_DIR", r"C:\Users\Christian\OneDrive - ceca.ufal.br\Projetos\Publication_DIC")
N, MARGIN, ROI, S = 512, 8, 330, 2
TARGET_MEAN = {"DSC_0012": 104.0, "DSC_0083": 64.0}
# region centres in image pixels (row, column) of the binned photo; realisation = list index
REGIONS = {
    "DSC_0012": [("viga 02 DSC_0050.NEF", 495, 1056), ("viga 04 DSC_0449.NEF", 495, 1056),
                 ("viga 06 DSC_0776.NEF", 495, 1056), ("viga 09 DSC_0264.NEF", 495, 264),
                 ("viga 10DSC_0457.NEF", 495, 1056)],
    "DSC_0083": [("DSC_4260.NEF", 358, 1438), ("DSC_4260.NEF", 758, 1038), ("DSC_4260.NEF", 758, 1438),
                 ("DSC_4260.NEF", 1158, 1038), ("DSC_4260.NEF", 1158, 1438)],
}
MODE = {"DSC_0012": "superpixel", "DSC_0083": "demosaic"}
_cache = {}


def _samples(fname, mode):
    """Photo as scene samples (half an image pixel): super-pixels (mean of the 2 x 2 Bayer cell) or demosaiced
    sensor pixels (mean of R, G, B)."""
    key = (fname, mode)
    if key not in _cache:
        import rawpy
        with rawpy.imread(os.path.join(PHOTO_DIR, fname)) as r:
            if mode == "superpixel":
                raw = r.raw_image_visible.astype(np.float64)
                pat, bl = r.raw_pattern, np.array(r.black_level_per_channel, float)
                h, w = raw.shape[0] // 2, raw.shape[1] // 2
                sp = np.zeros((h, w))
                for i in range(2):
                    for j in range(2):
                        sp += raw[i::2, j::2][:h, :w] - bl[pat[i, j]]
                _cache[key] = sp / 4.0
            else:
                rgb = r.postprocess(gamma=(1, 1), no_auto_bright=True, output_bps=16, use_camera_wb=False,
                                    user_wb=[1.0, 1.0, 1.0, 1.0], output_color=rawpy.ColorSpace.raw, user_flip=0,
                                    demosaic_algorithm=rawpy.DemosaicAlgorithm.AHD)
                _cache[key] = rgb.astype(np.float64).mean(axis=2)
    return _cache[key]


def lowpass_nyquist(a, s=S):
    """Sharp (brick-wall) low-pass at 0.5 cycle per image pixel = 0.5 / s cycle per sample (separable in x and y)."""
    F = np.fft.fft2(a - a.mean())
    fy, fx = np.fft.fftfreq(a.shape[0])[:, None], np.fft.fftfreq(a.shape[1])[None, :]
    F[(np.abs(fy) > 0.5 / s) | (np.abs(fx) > 0.5 / s)] = 0.0
    return np.fft.ifft2(F).real + a.mean()


def scene_source(texture, rep, lowpass=False):
    fname, cy, cx = REGIONS[texture][rep]
    a = _samples(fname, MODE[texture])
    half = (N // 2 + MARGIN) * S                      # 528 samples
    y0, x0 = cy * S - half, cx * S - half
    if y0 < 0 or x0 < 0 or y0 + 2 * half > a.shape[0] or x0 + 2 * half > a.shape[1]:
        raise ValueError("region %s r%d outside the photo" % (texture, rep))
    crop = a[y0:y0 + 2 * half, x0:x0 + 2 * half]
    if lowpass:
        # filter a larger patch and cut it afterwards, so that the periodic FFT edges stay outside the window
        pad = 64
        big = a[max(y0 - pad, 0):y0 + 2 * half + pad, max(x0 - pad, 0):x0 + 2 * half + pad]
        oy, ox = y0 - max(y0 - pad, 0), x0 - max(x0 - pad, 0)
        crop = lowpass_nyquist(big)[oy:oy + 2 * half, ox:ox + 2 * half]
    img = crop.reshape(crop.shape[0] // S, S, crop.shape[1] // S, S).mean(axis=(1, 3))
    c, h = img.shape[0] // 2, ROI // 2
    gain = TARGET_MEAN[texture] / img[c - h:c + h, c - h:c + h].mean()
    info = dict(photo=fname, mode=MODE[texture], centre_row=cy, centre_col=cx, sample_y0=int(y0), sample_x0=int(x0),
                size=int(2 * half), gain=float(gain), lowpass=bool(lowpass))
    return gain * crop, info


def ref_image(texture, rep, lowpass=False):
    crop, _ = scene_source(texture, rep, lowpass)
    img = crop.reshape(crop.shape[0] // S, S, crop.shape[1] // S, S).mean(axis=(1, 3))
    return img[MARGIN:MARGIN + N, MARGIN:MARGIN + N].astype(np.float32)
