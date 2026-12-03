# -*- coding: utf-8 -*-
"""
Self-test of the DIC plugin (run inside itom after building the plugin).

Generates synthetic speckle images with the revised generator (exact Lagrangian reference via
displacementOnly), runs subset DIC (DICDisplacement) with different settings and prints error statistics.

For every load case three diagnostics are printed first:
  - error of the initial guess alone (multi-scale FFT, maxIter=0)
  - result when starting from the rounded exact displacement (initialGuessType=0 with given disCoeff),
    i.e. the optimiser without the influence of the initial guess
Expected with the 2026 fixes (512 x 512 speckle, ~3 px speckles, no noise, 41 px subsets):
  - cubic/quintic/septic B-spline: median |error| ~0.002-0.003 px, bias < 0.002 px, (almost) all converged
  - bilinear: median |error| ~0.01 px
  - affine shape function in bending / diametral compression: systematic error (shape-function mismatch)
"""
import time
import numpy as np
from itom import dataObject, filter

N = 512
rng = np.random.default_rng(7)

def speckle(n=N, sigma=1.0, density=0.06):
    f = (rng.random((n, n)) < density).astype(float)
    k = np.fft.fftfreq(n)
    KX, KY = np.meshgrid(k, k)
    im = np.real(np.fft.ifft2(np.fft.fft2(f) * np.exp(-2 * (np.pi * sigma) ** 2 * (KX ** 2 + KY ** 2))))
    return (20 + 200 * (im - im.min()) / (im.max() - im.min())).astype(np.float32)

ref = dataObject(speckle())

# (name, type, disCoeff, keyword args)  - tr=200 mm -> scale = N / 200 px/mm
cases = [
    ("RBM 0.3/0.7", 0, [0.3, 0.7], {}),
    ("UT eps=0.03", 1, [0], {"T": 0.03 * 0.15}),
    ("PB kappa=4e-4/mm", 2, [0], {"M": 4e-4 * 0.15 * 1e12}),
    ("DC", 4, [0], {"Pc": 2.0 * 0.15 * np.pi * 1e3 / 2}),
]

configs = {
    "SS bilinear quad LM": dict(interpolAlgo=0, optimizer=0, criterion=0, shapeOrder=2),
    "SS B3 quad LM": dict(interpolAlgo=1, optimizer=0, criterion=0, shapeOrder=2),
    "SS B3 quad GN": dict(interpolAlgo=1, optimizer=1, criterion=0, shapeOrder=2),
    "SS B5 quad LM": dict(interpolAlgo=2, optimizer=0, criterion=0, shapeOrder=2),
    "SS B7 quad LM": dict(interpolAlgo=3, optimizer=0, criterion=0, shapeOrder=2),
    "SS B3 quad LM SSD": dict(interpolAlgo=1, optimizer=0, criterion=1, shapeOrder=2),
    "SS B3 affine LM": dict(interpolAlgo=1, optimizer=0, criterion=0, shapeOrder=1),
}

h, step = 20, 48
cs = np.arange(80, N - 80, step)
CX, CY = np.meshgrid(cs, cs)
pos = np.c_[CX.ravel(), CY.ravel(), np.full(CX.size, 2 * h + 1), np.full(CX.size, 2 * h + 1)].astype(np.float64)
posObj = dataObject(pos)

def report(label, coeff, truth, status, dt):
    u = np.array(coeff)[:, :2]
    e = u - truth
    a = np.hypot(e[:, 0], e[:, 1])
    st = np.array(status).ravel() if status is not None else np.zeros(len(a))
    print("   %-26s median|e| %.4f  p95 %.4f  bias (%+.4f, %+.4f)  converged %3.0f%%  iter %5.1f  %6.0f POI/s"
          % (label, np.median(a), np.percentile(a, 95), e[:, 0].mean(), e[:, 1].mean(),
             100 * np.mean(st > 0), np.mean(np.abs(st)), len(a) / dt))

for name, typ, coeffs, kw in cases:
    deformed = dataObject()
    filter("DICGenImages", ref, deformed, typ, dataObject(np.array(coeffs, dtype=np.float32)), **kw)
    truth = dataObject()
    filter("DICGenImages", dataObject(pos[:, :2].copy()), truth, typ, dataObject(np.array(coeffs, dtype=np.float32)),
           displacementOnly=1, refSizeX=N, refSizeY=N, **kw)
    truth = np.array(truth)
    print("\n%s  (max |u| %.2f px)" % (name, np.hypot(truth[:, 0], truth[:, 1]).max()))

    # diagnostics 1: initial guess only
    coeff, cc, status = dataObject(), dataObject(), dataObject()
    t0 = time.perf_counter()
    filter("DICDisplacement", ref, deformed, posObj, coeff, cc, maxIter=0, initialGuessType=4, status=status)
    report("[initial guess only]", coeff, truth, None, time.perf_counter() - t0)

    # diagnostics 2: optimiser started from the rounded exact displacement
    start = np.zeros((len(pos), 12), dtype=np.float32)
    start[:, :2] = np.round(truth)
    coeff, cc, status = dataObject(start.copy()), dataObject(), dataObject()
    t0 = time.perf_counter()
    filter("DICDisplacement", ref, deformed, posObj, coeff, cc, maxIter=100, threshold=1e-4, initialGuessType=0,
           status=status, interpolAlgo=1, optimizer=0)
    report("[B3 LM from exact start]", coeff, truth, status, time.perf_counter() - t0)

    for cname, cfg in configs.items():
        coeff, cc, status = dataObject(), dataObject(), dataObject()
        t0 = time.perf_counter()
        filter("DICDisplacement", ref, deformed, posObj, coeff, cc, maxIter=100, threshold=1e-4,
               initialGuessType=4, status=status, **cfg)
        report(cname, coeff, truth, status, time.perf_counter() - t0)

# ---------------------------------------------------------------------------------------------
# Full-field (global, Q4) DIC: contiguous cells (odd cell size, spacing = cell size), nodes at the cell
# corners. disCoeff returns one row per node: x, y, u, v. The reference is evaluated at the node positions.
# Q4 elements are bilinear, so quadratic fields (bending, diametral compression) show a discretisation error.
# ---------------------------------------------------------------------------------------------
t = 33
cf = np.arange(96, N - 96, t)
FX, FY = np.meshgrid(cf, cf)
cellsFF = dataObject(np.c_[FX.ravel(), FY.ravel(), np.full(FX.size, t), np.full(FX.size, t)].astype(np.float64))
configsFF = {
    "FF bilinear LM": dict(interpolAlgo=0, optimizer=0, criterion=0),
    "FF B3 LM": dict(interpolAlgo=1, optimizer=0, criterion=0),
    "FF B3 GN": dict(interpolAlgo=1, optimizer=1, criterion=0),
    "FF B5 LM": dict(interpolAlgo=2, optimizer=0, criterion=0),
    "FF B3 LM SSD": dict(interpolAlgo=1, optimizer=0, criterion=1),
}
print("\n=== full-field (Q4), %d x %d cells of %d px" % (len(cf), len(cf), t))
for name, typ, coeffs, kw in cases:
    deformed = dataObject()
    filter("DICGenImages", ref, deformed, typ, dataObject(np.array(coeffs, dtype=np.float32)), **kw)
    print("\n%s" % name)
    for cname, cfg in configsFF.items():
        coeff, cc, status = dataObject(), dataObject(), dataObject()
        t0 = time.perf_counter()
        filter("DICDisplacementFF", ref, deformed, cellsFF, coeff, cc, maxIter=100, threshold=1e-4,
               initialGuessType=4, cellType=0, status=status, **cfg)
        dt = time.perf_counter() - t0
        res = np.array(coeff)
        truth = dataObject()
        filter("DICGenImages", dataObject(res[:, :2].copy()), truth, typ, dataObject(np.array(coeffs, dtype=np.float32)),
               displacementOnly=1, refSizeX=N, refSizeY=N, **kw)
        e = res[:, 2:4] - np.array(truth)
        a = np.hypot(e[:, 0], e[:, 1])
        st = int(np.array(status).ravel()[0])
        print("   %-26s median|e| %.4f  p95 %.4f  bias (%+.4f, %+.4f)  %s after %d iterations  %.2f s"
              % (cname, np.median(a), np.percentile(a, 95), e[:, 0].mean(), e[:, 1].mean(),
                 "converged" if st > 0 else "NOT converged", abs(st), dt))

# Speed test: dense grid (every 8 px, 33 px subsets), cubic B-spline, LM, rigid shift (0.4, 0.3) px.
# initialGuessType=0 measures the (parallel) optimisation alone, 4 includes the serial FFT initial guess.
g = np.arange(80, N - 80, 8)
GX, GY = np.meshgrid(g, g)
dense = dataObject(np.c_[GX.ravel(), GY.ravel(), np.full(GX.size, 33), np.full(GX.size, 33)].astype(np.float64))
deformed = dataObject()
filter("DICGenImages", ref, deformed, 0, dataObject(np.array([0.4, 0.3], dtype=np.float32)))
for guess in (4, 0):
    coeff, cc = dataObject(), dataObject()
    t0 = time.perf_counter()
    filter("DICDisplacement", ref, deformed, dense, coeff, cc, interpolAlgo=1, initialGuessType=guess, threshold=1e-4)
    dt = time.perf_counter() - t0
    print("\nspeed: %d subsets 33x33, initialGuessType=%d: %.2f s  (%.0f POI/s)" % (GX.size, guess, dt, GX.size / dt))
