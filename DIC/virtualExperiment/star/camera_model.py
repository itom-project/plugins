# -*- coding: utf-8 -*-
"""
Physically based image formation for DIC virtual experiments (camera model).

Image formation as in a real camera, without using the DIC interpolation model:
  1. Scene: a continuous speckle texture, represented on a fine grid with S samples per camera pixel (supersampling).
     Speckles = Poisson-distributed dots filtered with a Gaussian (speckle radius), plus an optional Gaussian optical PSF.
  2. Deformation: the deformed scene is I_def(x) = I_ref(X(x)) with x = X + u(X) (Lagrangian forward displacement,
     brightness constancy); X(x) is found by fixed-point iteration.
  3. Pixel integration (area averaging, fill factor 100 %): every camera pixel is the mean of G x G sub-samples of
     the continuous scene over its area - for the reference AND the deformed image, so both pass through the same
     camera model.
  4. Sensor: optional heteroscedastic noise (variance a + b * I) and quantisation to `bits`.

Why this avoids the "inverse crime": the scene is sampled S times finer than the camera, so the scene interpolation
(cubic spline on the fine grid) has an error ~S^-4 smaller than the camera-level interpolation the DIC uses; the
camera images are produced by area integration, not by the B-spline or bilinear model used inside the DIC. (The
2018 generator integrated the pixelated reference image - a piecewise-constant scene - which favoured bilinear
interpolation; the 2026 plugin generator used a septic B-spline of the camera image - which favours B7.)

Pixel convention (as in the DIC plugin): pixel (row r, column c) is centred at (x = c, y = r) and covers
[c - 0.5, c + 0.5] x [r - 0.5, r + 0.5]. Fine-grid sample j sits at camera coordinate (j + 0.5) / S - 0.5.

Requires numpy and scipy. Runs in plain Python (no itom needed).
"""
import numpy as np
from scipy import ndimage


def make_scene(height, width, S=4, density=0.06, speckle_sigma=1.0, psf_sigma=0.0, grey=(20.0, 220.0), seed=0,
               margin=8):
    """Continuous reference scene on a fine grid.

    height, width : camera image size (px); the scene gets `margin` extra camera pixels on every side
    S             : fine samples per camera pixel
    density       : dots per camera pixel^2
    speckle_sigma : speckle radius (std of the Gaussian, camera px)
    psf_sigma     : optical point spread function (std, camera px), combined with the speckle blur
    Returns a dict with the fine-grid spline coefficients and the mapping parameters.
    """
    rng = np.random.default_rng(seed)
    H, W = (height + 2 * margin) * S, (width + 2 * margin) * S
    n_dots = rng.poisson(density * (height + 2 * margin) * (width + 2 * margin))
    dots = np.zeros((H, W))
    np.add.at(dots, (rng.integers(0, H, n_dots), rng.integers(0, W, n_dots)), 1.0)
    sigma = np.hypot(speckle_sigma, psf_sigma) * S
    im = ndimage.gaussian_filter(dots, sigma, mode="wrap", truncate=5.0)
    # coverage-like saturation: an isolated speckle reaches ~80 % contrast, overlapping speckles saturate to black
    peak = 1.0 / (2.0 * np.pi * sigma ** 2)
    im = 1.0 - np.exp(-1.6 * im / peak)
    scene = grey[1] - (grey[1] - grey[0]) * im        # dark speckles on a bright background
    return dict(coef=ndimage.spline_filter(scene, order=3, mode="mirror"), S=S, margin=margin, height=height, width=width)


def scene_from_image(img, S, margin=0):
    """Use a high-resolution image (e.g. a photo at S times the camera resolution) as the scene."""
    h, w = img.shape[0] // S - 2 * margin, img.shape[1] // S - 2 * margin
    return dict(coef=ndimage.spline_filter(img.astype(np.float64), order=3, mode="mirror"), S=S, margin=margin,
                height=h, width=w)


def sample_scene(scene, X, Y):
    """Scene intensity at camera coordinates (X, Y) of the reference configuration."""
    S, m = scene["S"], scene["margin"]
    xs = (X + m + 0.5) * S - 0.5
    ys = (Y + m + 0.5) * S - 0.5
    return ndimage.map_coordinates(scene["coef"], [ys.ravel(), xs.ravel()], order=3, mode="mirror",
                                   prefilter=False).reshape(X.shape)


def preimage(x, y, ufun, iters=30, tol=1e-10):
    """Solve x = X + u(X) for X (fixed point). ufun(X, Y) -> (ux, uy) in camera px."""
    X, Y = x.copy(), y.copy()
    for _ in range(iters):
        ux, uy = ufun(X, Y)
        Xn, Yn = x - ux, y - uy
        d = max(np.abs(Xn - X).max(), np.abs(Yn - Y).max())
        X, Y = Xn, Yn
        if d < tol:
            break
    return X, Y


def render(scene, ufun=None, G=4):
    """Camera image (float) of the scene, deformed by ufun (None = reference), area-averaged over G x G sub-samples."""
    h, w = scene["height"], scene["width"]
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
    off = (np.arange(G) + 0.5) / G - 0.5
    acc = np.zeros((h, w))
    for oy in off:
        for ox in off:
            x, y = xx + ox, yy + oy
            if ufun is not None:
                x, y = preimage(x, y, ufun)
            acc += sample_scene(scene, x, y)
    return acc / (G * G)


def sensor(img, noise_a=0.0, noise_b=0.0, bits=8, seed=None, vmax=255.0):
    """Heteroscedastic Gaussian noise (variance a + b * I, grey values) and quantisation."""
    out = img.astype(np.float64)
    if noise_a > 0 or noise_b > 0:
        rng = np.random.default_rng(seed)
        out = out + rng.normal(size=out.shape) * np.sqrt(noise_a + noise_b * np.clip(out, 0, None))
    if bits:
        levels = 2 ** bits - 1
        out = np.clip(np.round(out / vmax * levels), 0, levels) * vmax / levels
    return out


# ---------------------------------------------------------------------------------------------------------------------
# DIC Challenge 2.0 "star" fields (Reu et al. 2022): vertical sinusoid, period varying linearly along x.
# Star 1/2: lambda = 10 + 140 / 2000 * x  (x = 1-based column, 501 x 2000 px), +-0.5 px displacement
# Star 3/4: same period law, +-5 % strain eps_yy
# Star 5/6: lambda = 10 + 290 / 4000 * (x - 1)  (501 x 4000 px)
# The centre row (y0) carries the full amplitude; the phase convention (cos about y0) should be checked against the
# official images (star_analysis.py detects the sign automatically).
# ---------------------------------------------------------------------------------------------------------------------
def star_period(x0based, kind="star1"):
    x = x0based + 1.0
    if kind in ("star5", "star6"):
        return 10.0 + 290.0 / 4000.0 * (x - 1.0)
    return 10.0 + 140.0 / 2000.0 * x


def star_field(kind="star1", y0=250.0, amplitude=0.5, strain=0.05):
    """Displacement function u(X, Y) for the star images (displacement or strain version)."""
    def u_disp(X, Y):
        lam = star_period(X, kind)
        return np.zeros_like(X), amplitude * np.cos(2 * np.pi * (Y - y0) / lam)

    def u_strain(X, Y):
        lam = star_period(X, kind)
        return np.zeros_like(X), strain * lam / (2 * np.pi) * np.sin(2 * np.pi * (Y - y0) / lam)

    return u_strain if kind in ("star3", "star4", "star6") else u_disp


if __name__ == "__main__":
    # quick self-check: rigid sub-pixel shift reproduces the scene shifted (no interpolation model of the camera grid)
    sc = make_scene(64, 64, S=4, seed=1)
    ref = render(sc)
    sh = render(sc, lambda X, Y: (np.full_like(X, 0.3), np.zeros_like(X)))
    print("reference grey range %.1f .. %.1f, mean |difference| for 0.3 px shift %.2f" % (ref.min(), ref.max(), np.abs(sh - ref).mean()))
