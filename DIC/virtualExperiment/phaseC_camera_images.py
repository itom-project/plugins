# -*- coding: utf-8 -*-
"""
Phase C (camera-model run) - generate all noise-free reference and deformed images with the physical camera model.

Image formation (camera_model.py, aligned with the DIC Challenge 2.0 generator):
  - synthetic speckle: continuous scene with 4 fine samples per camera pixel, Gaussian speckles (radius 1 px) with
    coverage saturation, optical PSF 0.5 px, texture calibrated to the Challenge star images (mean grey ~115,
    MIG ~21.7 grey values/px);
  - beam photos DSC_0012 / DSC_0083: the RAW (NEF) Bayer data are combined into 2 x 2 super-pixels (no demosaicing
    interpolation) and used as the scene with 2 fine samples per camera pixel (one camera pixel = 2 x 2 super-pixels);
    random 1056 x 1056 super-pixel windows on the beam, away from the notch; common gain (natural contrast kept);
  - deformation by pre-image (Lagrangian forward field of DICGenImages, re-implemented here and checked against the
    plugin's reference values), area integration over 4 x 4 sub-samples per pixel, for reference AND deformed image.
Noise and 8-bit quantisation are added later by the driver (seeded per image pair).

Output: <ROOT>/camera_images/b<k>/<texture>_r<rep>_ref.npy and ..._<field>.npy (float32, 512 x 512) and
        camera_images/manifest.json (load parameters, gains, windows).
Resumable: existing files are skipped. Runtime: about 20-40 min (DC fields dominate).

Usage: python phaseC_camera_images.py [root]      (default F:/DIC/phaseC_2026)
Needs numpy, scipy, rawpy (pip install rawpy) and the files phaseC_driver.py (root) and star/camera_model.py.
"""
import os
import sys
import json
import time
import numpy as np

ROOT = sys.argv[1] if len(sys.argv) > 1 else r"F:/DIC/phaseC_2026"
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "star"))
import phaseC_driver as drv      # noqa: E402  (design, seeds; itom import inside is optional)
import camera_model as cm        # noqa: E402

import phaseC_textures_v2 as tv2  # noqa: E402  (independent concrete regions, version 2)
OUT = os.path.join(ROOT, "camera_images" + drv.VERSION)
NEF_DIR = os.path.join(os.path.dirname(os.path.abspath(ROOT)), "Statistics", "Images_Beam")
N = drv.N
S_SPECKLE, S_PHOTO, G, MARGIN = 4, 2, 4, 8
SPECKLE = dict(density=0.06, speckle_sigma=1.0, psf_sigma=0.5, grey=(44.4, 164.4))
PHOTO_GAIN = 200.0 / 3523.0          # DSC_0012 beam 99.5 % percentile (super-pixel counts) -> grey 200
# admissible window origins (super-pixel coordinates) on the beam, away from the notch and the beam edges
PHOTO_WINDOWS = {"DSC_0012": dict(y=(470, 594), x=[(50, 394), (1560, 1894)]),
                 "DSC_0083": dict(y=(340, 654), x=[(50, 374), (1540, 1894)])}
E_MOD, NU, I_MOM, TE, TR = 0.15, 0.3, 1.0e12, 1.0e3, 200.0     # DICGenImages defaults


# ------------------------------------------------------------------------------------------- forward field
def forward_u(typ, coeffs, kw, X, Y, size=N):
    """Lagrangian forward displacement of DICGenImages at DIC coordinates (pixel centres at integers)."""
    Xg, Yg = np.asarray(X, float) + 0.5, np.asarray(Y, float) + 0.5       # generator coordinates
    scale = size / TR
    c = size / 2.0
    dxp, dyp = Xg - c, Yg - c
    if typ == 0:
        return np.full_like(Xg, coeffs[0]), np.full_like(Xg, coeffs[1] if len(coeffs) > 1 else 0.0)
    if typ == 1:
        eps = kw["T"] / E_MOD
        return eps * dxp, -NU * eps * dyp
    if typ == 2:
        kappa = kw["M"] / (E_MOD * I_MOM)
        return -kappa * dxp * dyp / scale, 0.5 * kappa * (dxp ** 2 + NU * dyp ** 2) / scale
    if typ == 4:
        Pc = kw["Pc"]
        R = size / 2.0
        theta = np.arctan2(dxp, dyp)
        ro = np.maximum(np.hypot(dxp, dyp) / R, 1e-12)
        ro2 = ro * ro
        ro4 = ro2 * ro2
        st, ct, c2t = np.sin(theta), np.cos(theta), np.cos(2.0 * theta)
        with np.errstate(all="ignore"):
            den = 1.0 + ro4 - 2.0 * ro2 * c2t
            at = np.arctan(ro * st / (1.0 + ro * ct)) + np.arctan(ro * st / (1.0 - ro * ct))
            lg = np.log(np.abs((1.0 + ro2 + 2.0 * ro * ct) / (1.0 + ro2 - 2.0 * ro * ct)))
            fac = -2.0 * Pc / E_MOD / np.pi / TE
            ur = fac * (-ro * (2.0 + ro2 + ro4 - (1.0 + 3.0 * ro2) * c2t) / den + st * at + ct * lg
                        + NU * (-ro * (1.0 - ro2) * (ro2 - c2t) / den - st * at))
            ut = fac * (ct * at - st * (2.0 * ro * (1.0 - ro2) * ct / den + lg)
                        - NU * ct * (2.0 * ro * (1.0 - ro2) * st / den + at))
            ux, uy = scale * (ur * st + ut * ct), scale * (ur * ct - ut * st)
        return ux, uy
    raise ValueError("type %d not supported" % typ)


def safe_field(typ, coeffs, kw):
    """u(X, Y) for the renderer: non-finite values (singular load points of the disc, outside the ROI) -> 0,
    magnitude limited to 50 px so that the pre-image iteration stays bounded there."""
    def f(X, Y):
        ux, uy = forward_u(typ, coeffs, kw, X, Y)
        ux = np.clip(np.nan_to_num(ux, nan=0.0, posinf=0.0, neginf=0.0), -50, 50)
        uy = np.clip(np.nan_to_num(uy, nan=0.0, posinf=0.0, neginf=0.0), -50, 50)
        return ux, uy
    return f


def calibrate(load, level):
    """Load parameter so that max |grad u| in the ROI = level - same grid and finite differences as the driver."""
    pname = {"UT": "T", "PB": "M", "DC": "Pc"}[load]
    h = drv.ROI / 2.0
    g = np.arange(N / 2 - h, N / 2 + h + 1e-9, 2.0)
    GX, GY = np.meshgrid(g, g)
    ux, uy = forward_u(drv.LOADS[load], [0.0], {pname: 1.0}, GX, GY)
    grads = [np.gradient(u, 2.0, axis=a) for u in (ux, uy) for a in (0, 1)]
    gmax = max(np.abs(gr).max() for gr in grads)
    return {pname: float(level / gmax)}


# ------------------------------------------------------------------------------------------- scenes
_photos = {}


def photo_superpixels(name):
    if name not in _photos:
        import rawpy
        r = rawpy.imread(os.path.join(NEF_DIR, name + ".NEF"))
        raw = r.raw_image_visible.astype(np.float64)
        pat, bl = r.raw_pattern, np.array(r.black_level_per_channel, float)
        h, w = raw.shape[0] // 2, raw.shape[1] // 2
        sp = np.zeros((h, w))
        for i in range(2):
            for j in range(2):
                sp += raw[i::2, j::2][:h, :w] - bl[pat[i, j]]
        _photos[name] = sp / 4.0
    return _photos[name]


def scene_for(block, texture, rep):
    rng = np.random.default_rng(drv.seed("tex_%d_%s_%d" % (block, texture, rep)))
    if texture == "speckle":
        return cm.make_scene(N, N, S=S_SPECKLE, seed=int(rng.integers(1, 2 ** 31 - 1)), margin=MARGIN, **SPECKLE), {}
    if drv.VERSION:
        crop, info = tv2.scene_source(texture, rep, lowpass=drv.VERSION.endswith("_lp"))   # fixed region, gain
        return cm.scene_from_image(crop, S_PHOTO, margin=MARGIN), info
    win = PHOTO_WINDOWS[texture]
    size = (N + 2 * MARGIN) * S_PHOTO
    oy = int(rng.integers(win["y"][0], win["y"][1] + 1))
    xr = win["x"][int(rng.integers(0, len(win["x"])))]
    ox = int(rng.integers(xr[0], xr[1] + 1))
    crop = PHOTO_GAIN * photo_superpixels(texture)[oy:oy + size, ox:ox + size]
    sc = cm.scene_from_image(crop, S_PHOTO, margin=MARGIN)
    return sc, dict(window_y=oy, window_x=ox, size=size)


# ------------------------------------------------------------------------------------------- main
def save_atomic(path, arr):
    tmp = path[:-4] + ".tmp.npy"
    np.save(tmp, arr.astype(np.float32))
    os.replace(tmp, path)


BUDGET = float(os.environ.get("CAM_TIME_BUDGET", "0"))   # seconds; 0 = no limit (stop starting new images after it)


def main():
    os.makedirs(OUT, exist_ok=True)
    man_path = os.path.join(OUT, "manifest.json")
    manifest = json.load(open(man_path)) if os.path.exists(man_path) else {}
    manifest["settings"] = dict(S_speckle=S_SPECKLE, S_photo=S_PHOTO, G=G, margin=MARGIN, speckle=SPECKLE,
                                photo_gain=PHOTO_GAIN, photo_windows=PHOTO_WINDOWS, N=N,
                                version=drv.VERSION, regions=tv2.REGIONS if drv.VERSION else None,
                                target_mean=tv2.TARGET_MEAN if drv.VERSION else None)
    t0 = time.time()
    for block in ((1,) if drv.VERSION.endswith("_lp") else (1, 2)):      # aliasing test: block 1 only
        d = os.path.join(OUT, "b%d" % block)
        os.makedirs(d, exist_ok=True)
        pairs = drv.design(block)
        fields = sorted({(p["shift"],) if block == 1 else (p["load"], p["level"]) for p, _ in pairs})
        for texture in drv.TEXTURES:
            for rep in range(drv.REPLICATES):
                base = os.path.join(d, "%s_r%d" % (texture, rep))
                todo = [f for f in fields if not os.path.exists(base + "_" + field_tag(block, f) + ".npy")]
                if os.path.exists(base + "_ref.npy") and not todo:
                    continue
                scene, info = scene_for(block, texture, rep)
                manifest.setdefault("windows", {})["b%d_%s_r%d" % (block, texture, rep)] = info
                if not os.path.exists(base + "_ref.npy"):
                    save_atomic(base + "_ref.npy", cm.render(scene, None, G))
                for f in todo:
                    if BUDGET and time.time() - t0 > BUDGET:
                        json.dump(manifest, open(man_path, "w"), indent=1)
                        print("time budget reached - run again to continue", flush=True)
                        return
                    if block == 1:
                        typ, coeffs, kw = 0, [f[0], 0.0], {}
                    else:
                        typ, coeffs, kw = drv.LOADS[f[0]], [0.0], calibrate(f[0], f[1])
                        manifest.setdefault("loads", {})["%s_l%g" % f] = kw
                    img = cm.render(scene, safe_field(typ, coeffs, kw), G)
                    save_atomic(base + "_" + field_tag(block, f) + ".npy", img)
                json.dump(manifest, open(man_path, "w"), indent=1)
                print("b%d %-8s r%d done (%d fields)  %.0f s" % (block, texture, rep, len(todo), time.time() - t0), flush=True)
    print("all images in", OUT)


def field_tag(block, f):
    return "s%.2f" % f[0] if block == 1 else "%s_l%g" % f


if __name__ == "__main__":
    main()
