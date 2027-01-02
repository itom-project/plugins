# Virtual experiment for the statistical evaluation of DIC settings

Code of the study

> C. Kohler, ..., "Statistical design and analysis of virtual experiments for optical measurement systems:
> digital image correlation as an example" (in preparation for Measurement Science and Technology).

The study evaluates the DIC plugin with a split-plot design of experiments (texture realisations as replicates,
image pairs as whole plots, DIC settings as sub-plots), split-plot ANOVA, a linear mixed model with error ratios and
equivalence tests, and an analysis of the shape of the error distribution (L-moments, coverage factors).
The run-level results, result tables and figures are archived at [Zenodo DOI - to be added]; the base images
(RAW photos, generated images, point-wise raw results, about 1 GB) are available from the authors on request.

The results of the paper were obtained with the DIC plugin at commit 42a65354 (first version) and 7c09ac06 with the
version-2 scripts of this folder (independent concrete regions, aliasing and binning tests).

## Contents

| File / folder | Content |
|---|---|
| `DIC_PhaseC_DOE_and_Analysis_Plan.pdf` | Design and analysis plan (the scripts refer to it as "plan 6.x") |
| `phaseC_camera_images.py` | Generates all test images with the camera model (needs numpy, scipy, rawpy) |
| `phaseC_textures_v2.py` | Version 2 of the concrete textures: fixed, independent regions (C1: five beams, blue LED; C2: cylinder, room light), optional low-pass for the aliasing test |
| `phaseC_merge_runs.py` | Merges the first version and version 2 into the data set of the paper (five textures S, C1-C4; suffix `_all`) |
| `phaseC_binning_test.py` | Binning test: real sub-pixel shifts by binning the RAW data vs camera-model pairs ("make" in Python, DIC in itom) |
| `phaseC_driver.py` | itom script: runs all DIC evaluations of blocks 1 and 2 (`GENERATOR = "camera"` or `"plugin"`; `VERSION = ""`, `"_v2"` or `"_v2_lp"`) |
| `phaseC_fix_ff_centres.py` | One-off repair of the global-DIC node positions in the first run (spline generator) |
| `star/` | Verification against the DIC Challenge 2.0 star images: camera model, synthetic stars, itom run, analysis |
| `analysis/py/` | Texture metrics and table S1, point-wise error decomposition, error-distribution statistics, maps, follow-up tests (section S8), figures 1 and 3 |
| `analysis/R/` | Statistical analysis (00-10, `99_run_all.R`), generator comparison (09), manuscript figures (11; files named after the figure numbers, Fig01-Fig09, FigS2, FigS3) |
| `analysis/README.md` | Order of execution and package installation |

## Camera model

`star/camera_model.py` is the camera model as used for the paper. The same functions are available in the plugin
GUI as `dicgui/cameraModel.py` (option "Image Formation: Camera Model" on the image generation page), extended by
the load cases of `DICGenImages` and convenience functions; with the same seeds both give identical images
(`tests/camera_model_test.py`).

## Reproducing the analysis

Paths default to `F:/DIC/phaseC_2026`; set them as described in `analysis/README.md`
(environment variable `PHASEC_DIR` for R, command-line arguments for the Python scripts).
Textures of the paper: S (speckle), C1 = `DSC_0012` and C2 = `DSC_0083` of version 2, C3 = `beam_nat` and
C4 = `beam_led` (the beam photos of the first version, there named `DSC_0083` and `DSC_0012`). The runs are
merged with `python phaseC_merge_runs.py <ROOT>` into `results_cam_all`, `results_all` and `camera_images_all`;
the R scripts use this data set by default (`PHASEC_SUFFIX = "_all"`; `"_v2"` or `""` for a single version).
With the archived run-level results:

```r
Sys.setenv(PHASEC_DIR = "<folder with results_cam_all, results_all, analysis, star>")
setwd(file.path(Sys.getenv("PHASEC_DIR"), "analysis", "R"))
Sys.setenv(PHASEC_RUN = "plugin"); source("99_run_all.R")
Sys.setenv(PHASEC_RUN = "cam");    source("99_run_all.R")
source("09_generator_comparison.R")
source("11_manuscript_figures.R")
```

R >= 4.3 with data.table, ggplot2, patchwork, lme4, lmerTest, emmeans, brglm2; Python >= 3.10 with numpy, scipy,
matplotlib (rawpy for the image generation).
