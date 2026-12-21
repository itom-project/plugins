# =====================================================================================================================
# 10_distribution.R - shape of the error distribution per run (skewness, kurtosis, L-moments, coverage factor)
#
# Input : output/data/distribution_block*.csv (py/phaseC_distribution.py) + phaseC.rds (01_prepare.R)
# Why   : an uncertainty statement "+-2 SD = 95 %" holds only for near-Gaussian errors; heavy tails, skewness or
#         bimodality reveal local failures, one-sided model error or noise-induced bias. Normality TESTS are not used
#         (hundreds of spatially correlated points per run: they reject almost always); the shape measures are
#         analysed as responses of the same split-plot design.
# Gaussian reference values: Ssk 0, Sku 3, tau3 0, tau4 0.1226, k95 1.960, k99 2.576, beyond 3 SD 0.27 %.
# Note  : the empirical k95 / k99 (and sample kurtosis) are biased low for few points: Gaussian errors give k99 = 2.12
#         with 25 points (65 px cells), 2.39 with 100 and 2.52 with 361. They are therefore divided by the Gaussian
#         reference for the same n (Monte Carlo, same estimator) -> k95_rel, k99_rel (1 = Gaussian). Without this, "size"
#         dominates the ANOVA of k99 as a pure sample-size artefact. tau4 is unbiased (0.1224-0.1229 for n = 25-361).
# =====================================================================================================================
source("00_setup.R")
D <- readRDS(file.path(DIR_DAT, "phaseC.rds"))
GAUSS <- c(tau3 = 0, tau4 = 0.1226, k95 = 1.960, k99 = 2.576, Sku = 3)

read_dist <- function(k, base) {
  f <- file.path(DIR_DAT, sprintf("distribution_block%d.csv", k))
  if (!file.exists(f)) stop(basename(f), " missing - run py/phaseC_distribution.py for this run first")
  d <- fread(f)
  d[, `:=`(tau4 = (tau4_x + tau4_y) / 2, abs_tau3 = (abs(tau3_x) + abs(tau3_y)) / 2,
           k95 = (k95_x + k95_y) / 2, k99 = (k99_x + k99_y) / 2, Sku = (Sku_x + Sku_y) / 2,
           frac_3sd = (frac_3sd_x + frac_3sd_y) / 2, A2 = (A2_x + A2_y) / 2)]
  merge(base, d, by = "run_id")
}
b1 <- read_dist(1, D$b1[excl_log == FALSE])
b2 <- read_dist(2, D$b2)

# Gaussian reference of the estimators for each number of points (same definitions as py/phaseC_distribution.py:
# quantile of |e - mean| / sd with ddof = 1, linear interpolation = R type 7 = numpy default)
gauss_ref <- function(n, reps = 20000, seed = 1) {
  set.seed(seed)
  k <- replicate(reps, { e <- rnorm(n); d <- abs(e - mean(e)) / sd(e); quantile(d, c(0.95, 0.99), names = FALSE, type = 7) })
  data.table(n = n, k95_ref = median(k[1, ]), k99_ref = median(k[2, ]),
             k95_ref_lo = quantile(k[1, ], 0.05), k95_ref_hi = quantile(k[1, ], 0.95),
             k99_ref_lo = quantile(k[2, ], 0.05), k99_ref_hi = quantile(k[2, ], 0.95))
}
add_ref <- function(d, name) {
  d[, n_pts := round((n_x + n_y) / 2)]
  ref <- rbindlist(lapply(sort(unique(d$n_pts)), gauss_ref))
  save_tab(ref, paste0("10_gaussian_reference_by_n_", name))
  d <- merge(d, ref, by.x = "n_pts", by.y = "n", all.x = TRUE)
  d[, `:=`(k95_rel = k95 / k95_ref, k99_rel = k99 / k99_ref)]
  d
}
b2 <- add_ref(b2, "b2")
b1 <- add_ref(b1, "b1")

# ---- 1. tables --------------------------------------------------------------------------------------------------------
shape_tab <- function(d, by) d[, .(runs = .N, median_tau4 = median(tau4, na.rm = TRUE), median_abs_tau3 = median(abs_tau3, na.rm = TRUE),
                                   median_k95 = median(k95, na.rm = TRUE), p90_k95 = quantile(k95, 0.9, na.rm = TRUE),
                                   median_k99 = median(k99, na.rm = TRUE), k95_ref = median(k95_ref), k99_ref = median(k99_ref),
                                   median_k95_rel = median(k95_rel, na.rm = TRUE), median_k99_rel = median(k99_rel, na.rm = TRUE),
                                   share_k99_above_ref_hi = mean(k99 > k99_ref_hi, na.rm = TRUE), mean_frac_3sd = mean(frac_3sd, na.rm = TRUE),
                                   share_k95_above_2.2 = mean(k95 > 2.2, na.rm = TRUE), median_Sku = median(Sku, na.rm = TRUE)),
                               by = by][order(get(by[1]))]
save_tab(shape_tab(b2, c("texture", "noise", "approach", "size")), "10_b2_shape_by_texture_noise_approach_size")
save_tab(shape_tab(b2, c("interp", "noise", "approach")), "10_b2_shape_by_interp_noise_approach")
save_tab(shape_tab(b2, c("load", "level", "approach", "size")), "10_b2_shape_by_load_level_approach_size")
save_tab(shape_tab(b2, c("optimizer", "interp")), "10_b2_shape_by_optimizer_interp")
save_tab(shape_tab(b1, c("texture", "noise", "interp", "approach")), "10_b1_shape_by_texture_noise_interp_approach")

# ---- 2. L-moment ratio diagram (tau4 vs tau3), one point per condition x configuration --------------------------------
lm_ref <- data.table(name = c("normal", "logistic", "Laplace", "uniform"), tau3 = 0, tau4 = c(0.1226, 0.1667, 0.2357, 0))
# generalised logistic / GEV curves are omitted; the symmetric reference points suffice for errors centred near zero
cell <- b2[, .(tau3 = median(c(tau3_x, tau3_y), na.rm = TRUE), tau4 = median(tau4, na.rm = TRUE)),
           by = .(texture, noise, load, level, approach, interp, size)]
p <- ggplot(cell, aes(tau3, tau4, colour = approach)) +
  geom_point(size = 0.9, alpha = 0.6) +
  geom_point(data = lm_ref, aes(tau3, tau4), inherit.aes = FALSE, shape = 4, size = 2.5, colour = "#191919") +
  geom_text(data = lm_ref, aes(tau3, tau4, label = name), inherit.aes = FALSE, size = 2.4, hjust = -0.15, colour = "#191919") +
  facet_grid(noise ~ texture, labeller = label_both) + scale_colour_fixed(labels = LAB$approach) +
  labs(x = expression("L-skewness " * tau[3]), y = expression("L-kurtosis " * tau[4]), colour = NULL,
       title = "Block 2 - L-moment ratio diagram of the pointwise errors (median over replicates)")
save_fig(p, "10_b2_lmoment_diagram", w = 18, h = 11)

# ---- 3. coverage factor: does +-1.96 SD cover 95 %? --------------------------------------------------------------------
# grey band = 5-95 % range of the same estimator for Gaussian errors with the same number of points
cov_plot <- function(v, lab, gauss) {
  ref <- unique(b2[, .(size, lo = get(paste0(v, "_ref_lo")), mid = get(paste0(v, "_ref")), hi = get(paste0(v, "_ref_hi")))])
  ggplot(b2, aes(size, get(v), fill = approach)) +
    geom_hline(yintercept = gauss, linetype = "dashed", colour = "#888888") +
    geom_crossbar(data = ref, aes(x = size, y = mid, ymin = lo, ymax = hi), inherit.aes = FALSE,
                  width = 0.9, fill = "#DDDDDD", colour = NA, alpha = 0.8) +
    geom_boxplot(outlier.size = 0.2, linewidth = 0.3) + facet_grid(noise ~ texture, labeller = label_both) +
    scale_fill_fixed(labels = LAB$approach) +
    labs(x = "subset / cell size (px)", y = paste("empirical coverage factor", v), fill = NULL,
         title = sprintf("Block 2 - %s coverage factor", lab),
         subtitle = sprintf("grey: 5-95 %% range for Gaussian errors with the same number of points; dashed: %.3f", gauss))
}
save_fig(cov_plot("k95", "95 %", GAUSS["k95"]), "10_b2_coverage_factor", w = 18, h = 11)
save_fig(cov_plot("k99", "99 %", GAUSS["k99"]), "10_b2_coverage_factor_99", w = 18, h = 11)

# ---- 4. split-plot ANOVA of the shape measures -------------------------------------------------------------------------
FACTORS <- c(WP_FACTORS$b2, SP_FACTORS$b2)
for (resp in c("tau4", "abs_tau3", "k95_rel", "k99_rel")) {
  d <- b2[is.finite(get(resp))]
  if (nrow(d) < nrow(b2)) log_msg("%s: %d runs without a value excluded", resp, nrow(b2) - nrow(d))
  fit <- aov(as.formula(paste(resp, "~ (", paste(FACTORS, collapse = " + "), ")^2 +", ERR$b2)), data = d)
  tab <- splitplot_table(fit)
  save_tab(tab, paste0("10_b2_anova_", resp))
  save_fig(eta_chart(tab, paste("Block 2 - generalised eta^2 of", resp)), paste0("10_b2_eta2_", resp), w = 16, h = 12)
}

# ---- 5. block 1: bimodality at zero shift and kurtosis vs shift --------------------------------------------------------
m <- b1[, .(tau4 = median(tau4, na.rm = TRUE), k95_rel = median(k95_rel, na.rm = TRUE)), by = .(texture, noise, shift_px, interp, approach)]
p <- ggplot(m, aes(shift_px, tau4, colour = interp)) + geom_hline(yintercept = GAUSS["tau4"], linetype = "dashed") +
  geom_line(linewidth = 0.6) + geom_point(size = 1) + facet_grid(approach + noise ~ texture, labeller = labeller(noise = label_both)) +
  scale_colour_fixed(labels = LAB$interp) +
  labs(x = "imposed sub-pixel shift (px)", y = expression(tau[4]), colour = NULL,
       title = "Block 1 - L-kurtosis of the errors vs shift (dashed: Gaussian; low values = flat / bimodal)")
save_fig(p, "10_b1_tau4_vs_shift", w = 18, h = 16)
log_msg("10_distribution done")
