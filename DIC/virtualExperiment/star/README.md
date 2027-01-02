# DIC Challenge 2.0 star test and physical camera model

## Files

| File | Runs in | Purpose |
|---|---|---|
| camera_model.py | Python (numpy, scipy) | physical image formation: continuous speckle scene (S = 4 samples per pixel), optional PSF, deformation by pre-image, area integration over each pixel (G x G sub-samples), heteroscedastic noise, quantisation |
| make_synthetic_star.py | Python | synthetic star sets synStar1 (noise-free) and synStar2 (noisy reference, noise floor, deformed), 501 x 2000 px, +-0.5 px, period 10-150 px |
| star_run_itom.py | itom | runs SS1, SS2 and FF (B3, B5; sizes 9-65 px) on the star sets, writes the centre-row profiles to results/star_profiles.csv |
| figS1_star_images.py | Python (numpy, matplotlib) | figure S1 of the supplementary material (imposed displacement, texture, profiles) |
| star_analysis.py | Python (numpy, matplotlib) | amplitude ratio vs period, spatial resolution l10 (12th-order fit, 10 % attenuation), bias criterion l10_dev, noise floor, MEI, theory curves (Savitzky-Golay for subsets, L2 projection for Q4) |

## Steps

1. Synthetic sets (already generated in images/synStar1, images/synStar2; to regenerate: `python make_synthetic_star.py`).
2. Official sets: download Star1, Star2 and Star5 of the 2D DIC Challenge 2.0 from https://sem.org/dic-challenge into
   images/Star1, images/Star2, images/Star5. Check the file names and enter them in `SETS` in star_run_itom.py
   (templates are commented out there).
3. itom: run star_run_itom.py (resumable; a few minutes per set).
4. `python star_analysis.py` → results/star_metrics.csv and figures.

## What to look for

* Measured l10 against the theory column: subsets should follow the Savitzky-Golay prediction (affine l10 ≈ 4 × subset
  size, quadratic about half of that). A systematic deviation points to an implementation problem.
* Full field: the L2 projection onto Q4 elements predicts an amplitude overshoot (ratio > 1) at medium periods;
  l10 (attenuation) and l10_dev (|bias| > 10 %) are both reported.
* Same settings on synStar2 (our camera model) and Star2 (BSpeckleRender, the Challenge generator) should give the
  same l10 and a comparable noise floor; the remaining difference is the texture and noise level, not the DIC.
* MEI = noise floor × l10, the Challenge's ranking value (mean of the three lowest values over the sizes); compare with
  the published code results in Reu et al. (2022).

## Notes

* Image formation follows the Challenge's own generator: an infinite-resolution texture, integrated over the pixel
  area, without the DIC interpolation model. That is what removes the inverse crime – the area averaging alone does not:
  averaging a pixelated reference (2018 generator) is itself an interpolation model (piecewise constant, close to bilinear).
* The star phase convention (cosine about the centre row) is an assumption; star_analysis.py detects the sign from the
  long periods, so the official images are evaluated correctly either way.
