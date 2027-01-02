# Phase C analysis – DIC virtual experiment

Implements the statistical analysis plan `../DIC_PhaseC_DOE_and_Analysis_Plan.pdf`. Section numbers in the scripts
("plan 6.x") refer to it.

## Order of execution

| Step | Where | Command | Output |
|---|---|---|---|
| 0 | itom | run `F:\DIC\phaseC_2026\phaseC_fix_ff_centres.py` **once** (repairs the full-field centre errors, keeps `block<k>_v1.csv`) | results\block1.csv, block2.csv, raw npz |
| 1 | Python | `python py\phaseC_texture_metrics.py` | output\data\texture_metrics.csv |
| 2 | Python | `python py\phaseC_pointwise.py` | output\data\pointwise_decomp_block*.csv, sysmaps_block*.npz |
| 3 | R / RStudio | open `R\PhaseC.Rproj`, then `source("99_run_all.R")` (about 3 min) | output\tables\*.csv, output\figures\*.png/pdf |
| 4 | Python (optional) | `python py\phaseC_maps.py "texture=speckle\|load=PB\|level=0.02\|noise=0" B5_LM_ZNSSD` | output\figures\maps_*.png |

Python needs numpy (step 1 imports `phaseC_driver.py`, itom is not needed) and matplotlib for step 4.
R: version ≥ 4.3; `00_setup.R` installs missing packages (data.table, ggplot2, patchwork, lme4, lmerTest, emmeans,
glmmTMB, brglm2, ARTool). Base directory: `F:/DIC/phaseC_2026` or the environment variable `PHASEC_DIR`.

## Installing the R packages

The packages listed above are **R packages** – they are installed inside R/RStudio, not with `pip`. Python needs only
`numpy` (and `matplotlib` for the maps): `pip install numpy matplotlib`.

`00_setup.R` installs missing R packages automatically. If this fails, run in the RStudio console:

```r
R.version.string                       # should be the current release (R 4.5 or newer)
options(repos = c(PPM = "https://packagemanager.posit.co/cran/latest", CRAN = "https://cloud.r-project.org"))
install.packages(c("data.table", "ggplot2", "patchwork", "lme4", "lmerTest", "emmeans",
                   "glmmTMB", "brglm2", "ARTool"), type = "binary")
```

Typical causes of "package … is not available" / "no source found": no CRAN mirror selected (fixed by `options(repos=…)`),
an R version for which no binaries exist yet (R-devel or a very old R – install the current release from
https://cran.r-project.org/bin/windows/base/), or a proxy blocking the download (RStudio: Tools → Global Options →
Packages, untick "Use secure download method" only if your network requires it).

## R scripts

| Script | Content (plan section) |
|---|---|
| 00_setup.R | packages, paths, factor levels, colours, split-plot ANOVA table with generalised η², helpers |
| 01_prepare.R | read results, factors, log10 responses, exclusions, covariates → output\data\phaseC.rds (6.1) |
| 02_descriptive.R | tables, main-effect and interaction plots with CIs over realisations, heat map (6.2) |
| 03_block1_bias.R | bias curves, harmonic model a0 + a1 sin 2πs + a2 sin 4πs, split-plot ANOVA, random error vs. theory, bias vs. σ²/MIG² (6.8) |
| 04_block2_anova.R | screening split-plot ANOVA (η²), mixed model, variance components, contrasts as ratios, TOST equivalence (6.3, 6.4) |
| 05_robustness.R | convergence and gross errors (bias-reduced logistic, GLMM check), iterations (6.5) |
| 06_cost.R | time ANOVA, Pareto fronts (6.6) |
| 07_decomposition.R | systematic / random error vs. size, scaling exponents (6.7) |
| 08_sensitivity.R | residual diagnostics, without the C3 (`beam_nat`)/σ=2 stratum, response comparison, ART (optional), cluster bootstrap (6.9) |
| 09_generator_comparison.R | camera model vs spline generator (inverse crime), figure 7 inputs |
| 10_distribution.R | L-moments and relative coverage factors (figures 8 and 9) |
| 11_manuscript_figures.R | figures 2, 4–9, S2, S3 of the paper (files Fig02 … FigS3; figures 1 and 3: py/11_manuscript_figures_schematics.py) |
| 99_run_all.R | runs 01–10 except 09, writes sessionInfo.txt |

## Notes

* Error strata: `Error(realisation / (load * level * noise))` (block 2) and `Error(realisation / (noise * shift))`
  (block 1) – the repeated-measures form of the plan's `Error(realisation / pair_id)`: each texture realisation is used
  for every image condition, the realisation × condition interactions are the whole-plot errors.
* Mixed-model inference uses Satterthwaite df (Kenward–Roger is not feasible for 19,440 runs; both coincide for
  balanced split-plot designs).
* Switches: `RUN_GLMMTMB` (04, heteroscedastic model), `RUN_ART` (08, slow), `B_BOOT` (08).

## Camera-model run (DIC Challenge aligned, December 2026)

Second Phase C run with physically formed images (continuous scene, area integration over the pixel, 8-bit,
heteroscedastic noise; photos from the RAW files via 2 x 2 super-pixels). Same design, same run ids.

| Step | Where | Command | Output |
|---|---|---|---|
| 1 | Python | `python phaseC_camera_images.py F:/DIC/phaseC_2026` (done: 210 images, needs rawpy) | camera_images/b1, b2, manifest.json |
| 2 | itom | phaseC_driver.py with `GENERATOR = "camera"`, pilot then full, BLOCK 1 and 2 | results_cam/block1.csv, block2.csv, raw/ |
| 3 | Python | `python py/phaseC_texture_metrics.py F:/DIC/phaseC_2026 F:/DIC/Statistics/Images_Beam F:/DIC/phaseC_2026/analysis/output_cam/data F:/DIC/phaseC_2026/camera_images` (done) | output_cam/data/texture_metrics.csv |
| 4 | Python | `python py/phaseC_pointwise.py F:/DIC/phaseC_2026/results_cam F:/DIC/phaseC_2026/analysis/output_cam/data` | output_cam/data/pointwise_* |
| 4b | Python | `python py/phaseC_distribution.py F:/DIC/phaseC_2026/results_cam F:/DIC/phaseC_2026/analysis/output_cam/data` (done for both runs) | output_cam/data/distribution_block*.csv |
| 5 | R | `Sys.setenv(PHASEC_RUN = "cam"); source("99_run_all.R")` (now includes 10_distribution.R) | output_cam/tables, figures |
| 6 | R | `source("09_generator_comparison.R")` (needs both runs prepared) | output_cam/tables/09_*, figures/09_* |

For the first run use `Sys.setenv(PHASEC_RUN = "plugin")` (outputs in output/).

## Paper data set: all runs, five textures (January 2027)

Version 2 (`VERSION = "_v2"` in phaseC_driver.py, regions in phaseC_textures_v2.py) replaced the overlapping photo
windows by independent regions; the first-version beams are kept as C3 and C4. Both generators, blocks 1 and 2:
4 800 + 32 400 runs each. The R scripts read `results_cam<SUFFIX>` / `results<SUFFIX>` and write
`output_cam<SUFFIX>` / `output<SUFFIX>`; `PHASEC_SUFFIX` defaults to `"_all"`.

| Step | Where | Command | Output |
|---|---|---|---|
| 1 | Python | `python phaseC_merge_runs.py F:/DIC/phaseC_2026` | results_cam_all, results_all, camera_images_all |
| 2 | Python | `python py/phaseC_distribution.py F:/DIC/phaseC_2026/results_cam_all F:/DIC/phaseC_2026/analysis/output_cam_all/data` | distribution_block*.csv |
| 3 | Python | `set PHASEC_TEXTURES=speckle,DSC_0012,DSC_0083,beam_nat,beam_led` then `python py/phaseC_texture_metrics.py F:/DIC/phaseC_2026 F:/DIC/Statistics/Images_Beam F:/DIC/phaseC_2026/analysis/output_cam_all/data F:/DIC/phaseC_2026/camera_images_all` | texture_metrics.csv |
| 4 | R | `Sys.setenv(PHASEC_RUN = "plugin"); source("99_run_all.R")`, then `"cam"`, then `source("09_generator_comparison.R")` | output_all, output_cam_all |
| 5 | R / Python | `source("11_manuscript_figures.R")` (UTF-8 locale); `python py/11_manuscript_figures_schematics.py F:/DIC/phaseC_2026` (needs manuscript_figures/inputs/fig_inputs_F1.npz with the five textures) | manuscript_figures/Fig*.png/pdf |
| 6 | Python | `python py/phaseC_followup_tests.py F:/DIC/phaseC_2026` (aliasing test results_cam_v2_lp, binning test) | output_cam_all/tables/S8_*.csv |
| 7 | Python | `python py/phaseC_texture_table.py F:/DIC/phaseC_2026/camera_images_all` | output_cam_all/tables/S1_texture_table.csv |

The pointwise decomposition (07) is optional and not used in the paper.
