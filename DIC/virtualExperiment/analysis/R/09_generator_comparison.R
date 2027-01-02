# =====================================================================================================================
# 09_generator_comparison.R - first run (plugin generator, septic B-spline scene, float images) versus camera-model run
# (continuous scene, area integration, 8-bit, heteroscedastic noise; aligned with the DIC Challenge 2.0)
#
# Question (inverse crime): do the conclusions on interpolation depend on how the images were generated? Evidence:
# a generator x interpolation interaction - e.g. the advantage of B5/B7 shrinking with the camera model.
# Needs analysis/output<SUFFIX>/data/phaseC.rds (PHASEC_RUN = "plugin") and analysis/output_cam<SUFFIX>/data/phaseC.rds ("cam"),
# i.e. 01_prepare.R run for both. Outputs to analysis/output_cam/{tables,figures} with prefix 09_.
# Note: texture realisations and noise draws differ between the runs, so the comparison is between conditions
# (geometric means over replicates), with realisation and pair as random effects nested in the generator.
# =====================================================================================================================
Sys.setenv(PHASEC_RUN = "cam")
source("00_setup.R")
f_plugin <- file.path(BASE, "analysis", paste0("output", SUFFIX), "data", "phaseC.rds")
f_cam <- file.path(BASE, "analysis", paste0("output_cam", SUFFIX), "data", "phaseC.rds")
stopifnot(file.exists(f_plugin), file.exists(f_cam))
P <- readRDS(f_plugin)
C <- readRDS(f_cam)

combine <- function(a, b) {
  a <- copy(a)[, generator := "plugin"]
  b <- copy(b)[, generator := "camera"]
  cols <- intersect(names(a), names(b))
  d <- rbind(a[, ..cols], b[, ..cols])
  d[, generator := factor(generator, levels = c("plugin", "camera"))]
  d[, realisation_g := factor(paste(generator, realisation))]
  d[, pair_g := factor(paste(generator, pair_id))]
  d
}
b1 <- combine(P$b1, C$b1)
b2 <- combine(P$b2, C$b2)

# ---- 1. block 1: bias curves and amplitude by generator --------------------------------------------------------------
curve <- b1[, .(bias = mean(bias_x), lo = mean(bias_x) - 2 * sd(bias_x) / sqrt(.N), hi = mean(bias_x) + 2 * sd(bias_x) / sqrt(.N)),
            by = .(generator, texture, noise, shift_px, approach, interp, size)]
save_tab(curve, "09_b1_bias_curves_by_generator")
p <- ggplot(curve[approach == "SS2" & size == "33"], aes(shift_px, bias, colour = interp, linetype = generator)) +
  geom_hline(yintercept = 0, colour = "#999999", linewidth = 0.3) + geom_line(linewidth = 0.6) + geom_point(size = 1) +
  facet_grid(texture ~ noise, scales = "free_y", labeller = label_both) + scale_colour_fixed(labels = LAB$interp) +
  labs(x = "imposed sub-pixel shift (px)", y = "bias in x (px)", colour = NULL, linetype = "images",
       title = "Block 1 - bias curves: plugin generator vs camera model (subset quadratic, 33 px)")
save_fig(p, "09_b1_bias_curves_by_generator", w = 18, h = 18)

harm <- b1[, {
  f <- lm(bias_x ~ sin(2 * pi * shift_px) + sin(4 * pi * shift_px))
  .(a0 = coef(f)[1], a1 = coef(f)[2])
}, by = .(generator, texture, realisation_g, noise, approach, interp, size)]
amp <- harm[, .(a1_mean = mean(a1), a1_se = sd(a1) / sqrt(.N), a0_mean = mean(a0)), by = .(generator, texture, noise, approach, interp, size)]
save_tab(dcast(amp, texture + noise + approach + interp + size ~ generator, value.var = c("a1_mean", "a1_se")),
         "09_b1_bias_amplitude_by_generator")

# ---- 2. block 2: interpolation ratios by generator ----------------------------------------------------------------
gm <- b2[, .(gm = gmean(med_abs)), by = .(generator, texture, noise, interp)]
w <- dcast(gm, generator + texture + noise ~ interp, value.var = "gm")
w[, `:=`(B3_vs_BL = B3 / BL, B5_vs_B3 = B5 / B3)]
save_tab(w, "09_b2_interp_ratios_by_generator")
p <- ggplot(gm, aes(interp, gm, colour = generator, group = generator)) + geom_line(linewidth = 0.6) + geom_point(size = 1.5) +
  facet_grid(noise ~ texture, scales = "free_y", labeller = label_both) + scale_y_log10() + scale_colour_fixed() +
  labs(x = "interpolation", y = "median |e| (px, geometric mean)", colour = "images",
       title = "Block 2 - interpolation effect with both image generators")
save_fig(p, "09_b2_interp_by_generator", w = 18, h = 11)

# ---- 3. mixed model: generator x configuration interactions (log10 median error) ------------------------------------
fml <- l_med_abs ~ generator * (texture * noise + load * level + interp * noise + approach * size + optimizer + criterion) +
  (1 | realisation_g) + (1 | pair_g)
mm <- lmer(fml, data = b2, control = lmerControl(calc.derivs = FALSE))
emm_options(lmerTest.limit = 40000)          # Satterthwaite df also for the combined data (38,880 runs)
an <- as.data.table(anova(mm, type = 3, ddf = "Satterthwaite"), keep.rownames = "term")
save_tab(an[order(-`F value`)], "09_b2_generator_mixed_model_anova")
# generator effect (camera / plugin) per interpolation x noise and per approach x size
r1 <- ratio_table(contrast(emmeans(mm, ~ generator | interp * noise), method = "revpairwise", adjust = "bonferroni"))
r2 <- ratio_table(contrast(emmeans(mm, ~ generator | approach * size), method = "revpairwise", adjust = "bonferroni"))
save_tab(r1, "09_b2_generator_ratio_by_interp_noise")
save_tab(r2, "09_b2_generator_ratio_by_approach_size")
# interpolation contrasts within each generator (the inverse-crime test: does B5/B3 change?)
r3 <- ratio_table(contrast(emmeans(mm, ~ interp | generator * noise), method = "consec", adjust = "bonferroni"))
save_tab(r3, "09_b2_interp_contrasts_by_generator")
print(r3[, .(contrast, generator, noise, ratio, ratio_lo, ratio_hi)])
log_msg("09_generator_comparison done")
