# -*- coding: utf-8 -*-
"""
Synthetic DIC Challenge 2.0-like "star" image sets rendered with the physical camera model (camera_model.py).

Purpose: (1) test the star pipeline before the official images are downloaded, (2) compare our image formation with
the official Challenge images (BSpeckleRender) - same DIC settings on both must give the same spatial resolution and
a comparable noise floor.

Sets written to <out>/<name>/ as float32 .npy (exact values) and 8-bit .png (viewing):
  synStar1 / synStar1c : noise-free, +-0.5 px displacement       ref.npy, def.npy
  synStar2 / synStar2c : noisy, +-0.5 px displacement            ref.npy, noisefloor.npy, def.npy
  without suffix: high-contrast texture (grey 20..220); suffix c: texture calibrated to the Challenge images
  (mean grey ~115, MIG ~21.6 grey values/px)
Image size 501 x 2000 px, centre row y0 = 250, 8-bit quantisation, heteroscedastic noise sigma ~ 2 grey values.

Usage: python make_synthetic_star.py [out_dir]   (default F:/DIC/phaseC_2026/star/images)
Runtime: about 1-2 min, memory about 1 GB.
"""
import os
import sys
import numpy as np
import camera_model as cm

OUT = sys.argv[1] if len(sys.argv) > 1 else r"F:/DIC/phaseC_2026/star/images"
H, W, Y0 = 501, 2000, 250.0
NOISE_A, NOISE_B = 1.0, 3.0 / 128.0      # variance a + b*I -> sigma = 2 grey values at I = 128


def save(folder, name, img):
    os.makedirs(folder, exist_ok=True)
    np.save(os.path.join(folder, name + ".npy"), img.astype(np.float32))
    try:
        from PIL import Image
        Image.fromarray(np.clip(np.round(img), 0, 255).astype(np.uint8)).save(os.path.join(folder, name + ".png"))
    except ImportError:
        pass


def make_sets(suffix="", grey=(20.0, 220.0), noise_b=NOISE_B):
    scene = cm.make_scene(H, W, S=4, density=0.06, speckle_sigma=1.0, psf_sigma=0.5, seed=2026, grey=grey)
    ref = cm.render(scene)
    dfm = cm.render(scene, cm.star_field("star1", y0=Y0, amplitude=0.5))
    d1 = os.path.join(OUT, "synStar1" + suffix)
    save(d1, "ref", cm.sensor(ref, bits=8))
    save(d1, "def", cm.sensor(dfm, bits=8))
    d2 = os.path.join(OUT, "synStar2" + suffix)
    save(d2, "ref", cm.sensor(ref, NOISE_A, noise_b, bits=8, seed=1))
    save(d2, "noisefloor", cm.sensor(ref, NOISE_A, noise_b, bits=8, seed=2))
    save(d2, "def", cm.sensor(dfm, NOISE_A, noise_b, bits=8, seed=3))
    print("synStar%s written - grey range %.1f .. %.1f, mean %.1f" % ("1/2" + suffix, ref.min(), ref.max(), ref.mean()))


def main():
    # high-contrast texture (grey 20..220, MIG about 36 grey values/px)
    make_sets("", (20.0, 220.0))
    # texture calibrated to the DIC Challenge 2.0 star images (mean grey about 115, minimum about 44,
    # MIG about 21.6 grey values/px, contrast factor 0.6) and to its noise (sigma 2.08 measured in the star images:
    # variance 1 + b*I with b = 0.029 gives 2.08 at the mean grey value 115)
    make_sets("c", (44.4, 164.4), noise_b=0.029)


if __name__ == "__main__":
    main()
