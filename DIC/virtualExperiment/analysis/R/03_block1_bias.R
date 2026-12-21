# =====================================================================================================================
# 03_block1_bias.R - block 1: sub-pixel interpolation bias, random error, theory comparison (plan 6.8, RQ1, RQ4)
# =====================================================================================================================
source("00_setup.R")
D <- readRDS(file.path(DIR_DAT, "phaseC.rds"))
b1 <- D$b1

# ---- 1. bias curves ------------------------------------------------------------------------------------------------
curve <- b1[, .(y = mean(bias_x)), by = .(texture, noise, shift_px, approach, interp, size, realisation)][
  , .(bias = mean(y), lo = mean(y) - qt(0.975, .N - 1) * sd(y) / sqrt(.N), hi = mean(y) + qt(0.975, .N - 1) * sd(y) / sqrt(.N)),
  by = .(texture, noise, shift_px, approach, interp, size)]
save_tab(curve, "03_b1_bias_curves")
for (sz in levels(b1$size)) {
  p <- ggplot(curve[size == sz], aes(shift_px, bias, colour = interp, fill = interp)) +
    geom_hline(yintercept = 0, colour = "#999999", linewidth = 0.3) +
    geom_ribbon(aes(ymin = lo, ymax = hi), alpha = 0.15, colour = NA) + geom_line(linewidth = 0.6) + geom_point(size = 1.2) +
    facet_grid(texture + noise ~ approach, scales = "free_y", labeller = labeller(approach = LAB$approach, noise = label_both)) +
    scale_colour_fixed(labels = LAB$interp) + scale_fill_fixed(labels = LAB$interp) +
    labs(x = "imposed sub-pixel shift s (px)", y = "bias in x (px)", colour = NULL, fill = NULL,
         title = sprintf("Block 1 - bias curves, size %s px (mean and 95 %% CI over 5 replicates)", sz))
  save_fig(p, paste0("03_b1_bias_curves_size", sz), w = 18, h = 22)
}

# ---- 2. harmonic model per replicate: bias(s) = a0 + a1 sin(2 pi s) + a2 sin(4 pi s) ---------------------------------
harm <- b1[, {
  f <- lm(bias_x ~ sin(2 * pi * shift_px) + sin(4 * pi * shift_px))
  cf <- coef(f)
  .(a0 = cf[1], a1 = cf[2], a2 = cf[3], resid_sd = sigma(f))
}, by = .(texture, rep, realisation, noise, approach, interp, size)]
save_tab(harm, "03_b1_harmonic_coefficients_per_replicate")
harm_sum <- harm[, lapply(.SD, function(v) c(mean(v), sd(v) / sqrt(.N))), by = .(texture, noise, approach, interp, size),
                 .SDcols = c("a0", "a1", "a2")]
harm_sum[, stat := rep(c("mean", "se"), .N / 2)]
harm_sum <- dcast(harm_sum, texture + noise + approach + interp + size ~ stat, value.var = c("a0", "a1", "a2"))
save_tab(harm_sum, "03_b1_harmonic_coefficients_summary")

# split-plot ANOVA of the amplitudes (realisation as subject, noise within realisation; sub-plot: approach, interp, size)
for (resp in c("a1", "a0")) {
  fit <- aov(as.formula(paste(resp, "~ texture * noise * approach * interp * size + Error(realisation / noise)")), data = harm)
  tab <- splitplot_table(fit)
  save_tab(tab, paste0("03_b1_anova_", resp))
  save_fig(eta_chart(tab, sprintf("Block 1 - generalised eta^2 of the bias coefficient %s", resp)), paste0("03_b1_eta2_", resp), w = 16, h = 12)
}
p <- ggplot(harm_sum, aes(interp, a1_mean, colour = approach, group = approach)) +
  geom_line(linewidth = 0.6) + geom_point(size = 1.5) +
  geom_errorbar(aes(ymin = a1_mean - 2 * a1_se, ymax = a1_mean + 2 * a1_se), width = 0.1) +
  facet_grid(noise ~ texture + size, scales = "free_y", labeller = label_both) + scale_colour_fixed(labels = LAB$approach) +
  labs(x = "interpolation", y = "amplitude a1 of sin(2 pi s) (px)", colour = NULL,
       title = "Block 1 - systematic sub-pixel error amplitude")
save_fig(p, "03_b1_amplitude_a1", w = 22, h = 11)

# ---- 3. split-plot ANOVA of random error and total error (log10) ---------------------------------------------------
# shift 0 is left out here: without noise it gives identical images (exact zeros, log undefined); dropping the shift
# level for both noise levels keeps the design balanced
d <- b1[shift != "0"]
d[, shift := droplevels(shift)]
for (resp in c("l_sd_xy", "l_med_abs", "l_p95_abs")) {
  fit <- aov(as.formula(paste(resp, "~ (texture + noise + shift + approach + interp + size)^3 +", ERR$b1)), data = d)
  tab <- splitplot_table(fit)
  save_tab(tab, paste0("03_b1_anova_", resp))
  save_fig(eta_chart(tab, paste("Block 1 - generalised eta^2,", resp)), paste0("03_b1_eta2_", resp), w = 16, h = 12)
}

# ---- 4. random error versus theory: sigma_u = sqrt(2) sigma / sqrt(SSSIG) ---------------------------------------------
if ("pred_sd_x" %in% names(b1)) {
  th <- b1[noise == "2", .(ratio_x = gmean(sd_x / pred_sd_x), ratio_y = gmean(sd_y / pred_sd_y), n = .N),
           by = .(texture, approach, interp, size)]
  save_tab(th, "03_b1_random_error_vs_theory")
  p <- ggplot(b1[noise == "2"], aes(pred_sd_x, sd_x, colour = interp)) + geom_abline(slope = 1, intercept = 0, linetype = "dashed") +
    geom_point(size = 0.8, alpha = 0.6) + facet_grid(approach ~ texture, labeller = labeller(approach = LAB$approach)) +
    scale_x_log10() + scale_y_log10() + scale_colour_fixed(labels = LAB$interp) +
    labs(x = "predicted random error sqrt(2) sigma / sqrt(SSSIG) (px)", y = "measured SD of e_x (px)", colour = NULL,
         title = "Block 1 - random error versus theory (sigma = 2)")
  save_fig(p, "03_b1_random_error_vs_theory", w = 18, h = 11)

  # ---- 5. noise-induced bias versus texture quality (sigma^2 / MIG^2) -------------------------------------------------
  q <- merge(harm[noise == "2"], unique(b1[noise == "2", .(realisation, size, mig)]), by = c("realisation", "size"))
  q[, x := (2 / mig)^2]
  p <- ggplot(q, aes(x, abs(a1) + 1e-5, colour = interp)) + geom_point(size = 1.3) +
    geom_smooth(method = "lm", formula = y ~ x, se = FALSE, linewidth = 0.4) +
    facet_grid(approach ~ size, labeller = labeller(approach = LAB$approach, size = label_both)) +
    scale_x_log10() + scale_y_log10() + scale_colour_fixed(labels = LAB$interp) +
    labs(x = expression(sigma^2 / MIG^2), y = "|a1| (px)", colour = NULL,
         title = "Block 1 - bias amplitude versus noise-to-texture ratio (sigma = 2)")
  save_fig(p, "03_b1_bias_vs_snr", w = 18, h = 11)
  fit <- lm(log10(abs(a1) + 1e-5) ~ log10(x) * interp + approach + size, data = q)
  save_tab(as.data.table(summary(fit)$coefficients, keep.rownames = "term"), "03_b1_bias_vs_snr_regression")
}
log_msg("03_block1_bias done")
