# =====================================================================================================================
# 99_run_all.R - run the complete Phase C analysis in order (working directory: analysis/R)
#
# Which run: Sys.setenv(PHASEC_RUN = "cam") (default, camera-model images) or "plugin" (first run) before sourcing.
# Before: python analysis/py/phaseC_texture_metrics.py and phaseC_pointwise.py with the folders of that run
#         and phaseC_distribution.py (see README.md); for the plugin run also phaseC_fix_ff_centres.py (done).
#         09_generator_comparison.R is run separately (needs both runs prepared).
# Runtime about 5 min (04 ~1.5 min, 08 with RUN_ART = TRUE considerably longer).
# =====================================================================================================================
scripts <- c("01_prepare.R", "02_descriptive.R", "03_block1_bias.R", "04_block2_anova.R", "05_robustness.R",
             "06_cost.R", "07_decomposition.R", "08_sensitivity.R", "10_distribution.R")
for (s in scripts) {
  cat("\n==========", s, "==========\n")
  t0 <- Sys.time()
  if (s == "07_decomposition.R") {        # optional: needs py/phaseC_pointwise.py output, not used in the paper
    r <- try(source(s, echo = FALSE, local = new.env()))
    if (inherits(r, "try-error")) { cat("07_decomposition.R skipped\n"); next }
  } else source(s, echo = FALSE, local = new.env())
  cat(sprintf("%s finished in %.0f s\n", s, as.numeric(difftime(Sys.time(), t0, units = "secs"))))
}
source("00_setup.R")
sink(file.path(OUT, "sessionInfo.txt"))
print(sessionInfo())
sink()
