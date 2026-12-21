# -*- coding: utf-8 -*-
"""
Test of the camera model (dicgui/cameraModel.py).

1. Reproducibility: fixed seeds must give the same images as the code used for the paper
   (Kohler et al., virtual experiment; virtualExperiment/star/camera_model.py) - checked via image sums.
2. Consistency with the DIC plugin (only inside itom): the forward displacement of cameraModel.forward_field must
   equal the exact reference of DICGenImages (displacementOnly=1) for all load cases.

Run in plain Python (part 1 only) or inside itom (both parts):  python camera_model_test.py
"""
import os
import sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "dicgui"))
import cameraModel as cm  # noqa: E402

ok = True

# ---- 1. reproducibility (reference values generated with the paper code, numpy 1.26 / scipy 1.11)
sc = cm.make_scene(64, 64, seed=3, **cm.PAPER_SPECKLE)
ref, dfm, u = cm.generate(sc, 0, disCoeff=[0.3, 0.0], seed=5)
checks = [("reference image", ref.sum(), 476015.0), ("shifted image 0.3 px", dfm.sum(), 475990.0)]
sc = cm.make_scene(64, 64, seed=3, **cm.PAPER_SPECKLE)
ref, dfm, u = cm.generate(sc, 1, T=0.02 * 0.15, seed=7)
checks.append(("uniaxial tension 0.02", dfm.sum(), 476043.0))
for name, got, exp in checks:
    good = abs(got - exp) <= 2.0          # tolerance: a few grey values from rounding on other numpy/scipy builds
    ok &= good
    print("%-24s sum %.0f (expected %.0f)  %s" % (name, got, exp, "OK" if good else "DIFFERENT"))

# ---- 2. forward field vs DICGenImages (needs itom with the DIC plugin)
try:
    from itom import dataObject, filter
except ImportError:
    print("itom not available - comparison with DICGenImages skipped")
else:
    N = 256
    img = dataObject(np.zeros((N, N), dtype=np.float32))
    cases = [(0, [0.3, -0.2], {}), (1, [0], {"T": 0.003}), (2, [0], {"M": 4.6e7}), (3, [0], {"Pa": 1e-4}),
             (4, [0], {"Pc": 77.0}), (5, [0.1, 0.2, 0.001, -0.002, 0.0005, 0.001, 1e-6, 0, 0, 2e-6, -1e-6, 0], {})]
    for typ, coeff, kw in cases:
        dc = dataObject(np.array(coeff, dtype=np.float64).reshape(-1, 1))
        out = dataObject()
        filter("DICGenImages", img, out, typ, dc, displacementOnly=1, **kw)
        ref_u = np.array(out)
        my_u = cm.displacement(typ, (N, N), coeff, **kw)
        m = np.isfinite(ref_u) & np.isfinite(my_u)
        d = np.abs(ref_u - my_u)[m].max()
        good = d < 1e-6
        ok &= good
        print("type %d: max |u_cameraModel - u_DICGenImages| = %.2e px  %s" % (typ, d, "OK" if good else "DIFFERENT"))

print("camera model test", "PASSED" if ok else "FAILED")
