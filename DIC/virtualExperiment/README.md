# Virtual experiment for the statistical evaluation of DIC settings

Code of the study

> C. Kohler, ..., "Statistical design and analysis of virtual experiments for optical measurement systems:
> digital image correlation as an example" (in preparation for Measurement Science and Technology).

The study evaluates the DIC plugin with a split-plot design of experiments (texture realisations as replicates,
image pairs as whole plots, DIC settings as sub-plots), split-plot ANOVA, a linear mixed model with error ratios and
equivalence tests, and an analysis of the shape of the error distribution (L-moments, coverage factors).
The run-level results, result tables and figures are archived at [Zenodo DOI - to be added]; the base images
(RAW photos, generated images, point-wise raw results, about 1 GB) are available from the authors on request.

The results of the paper were obtained with the DIC plugin at commit 42a65354.

## Contents

| File / folder | Content |
|---|---|
| `DIC_PhaseC_DOE_and_Analysis_Plan.pdf` | Design and analysis plan (the scripts refer to it as "plan 6.x") |
| `phaseC_camera_images.py` | Generates all test images with the camera model (needs numpy, scipy, rawpy) |
| `phaseC_driver.py` | itom script: runs all DIC evaluations of blocks 1 and 2 (`GENERATOR = "camera"` or `"plugin"`) |
| `phaseC_fix_ff_centres.py` | One-off repair of the global-DIC node positions in the first run (spline generator) |
| `star/` | Verification against the DIC Challenge 2.0 star images: camera model, synthetic stars, itom run, analysis |
| `analysis/py/` | Texture metrics, point-wise error decomposition, error-distribution statistics, maps, figures F1 and F3 |
| `analysis/R/` | Statistical analysis (00-10, `99_run_all.R`), generator comparison (09), manuscript figures (11) |
| `analysis/README.md` | Order of execution and package installation |

## Camera model

`star/camera_model.py` is the camera model as used for the paper. The same functions are available in the plugin
GUI as `dicgui/cameraModel.py` (option "Image Formation: Camera Model" on the image generation page), extended by
the load cases of `DICGenImages` and convenience functions; with the same seeds both give identical images
(`tests/camera_model_test.py`).

## Reproducing the analysis

Paths default to `F:/DIC/phaseC_2026`; set them as described in `analysis/README.md`
(environment variable `PHASEC_DIR` for R, command-line arguments for the Python scripts).
With the archived run-level results:

```r
Sys.setenv(PHASEC_DIR = "<folder with results_cam, results, analysis, star>")
setwd(file.path(Sys.getenv("PHASEC_DIR"), "analysis", "R"))
Sys.setenv(PHASEC_RUN = "plugin"); source("99_run_all.R")
Sys.setenv(PHASEC_RUN = "cam");    source("99_run_all.R")
source("09_generator_comparison.R")
source("11_manuscript_figures.R")
```

R >= 4.3 with data.table, ggplot2, patchwork, lme4, lmerTest, emmeans, brglm2; Python >= 3.10 with numpy, scipy,
matplotlib (rawpy for the image generation).
