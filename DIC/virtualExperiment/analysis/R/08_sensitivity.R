# =====================================================================================================================
# 08_sensitivity.R - diagnostics and sensitivity analyses (plan 6.9)
#
#  1. residual diagnostics of the mixed model (QQ plot, residuals vs fitted, residual SD per texture x noise)
#  2. screening ANOVA without the beam_nat (C3) / sigma = 2 stratum (failure regime)
#  3. rank comparison of the eta^2 for median, p95 and rmse (from 04)
#  4. aligned-rank-transform ANOVA (ARTool) for the sub-plot factors - distribution-free check (slow, optional)
#  5. cluster bootstrap over realisations for key contrasts (model-free geometric-mean ratios)
# Requires 04_block2_anova.R to have been run (mixed model rds, screening tables).
# =====================================================================================================================
source("00_setup.R")
D <- readRDS(file.path(DIR_DAT, "phaseC.rds"))
b2 <- D$b2
RUN_ART <- FALSE     # ARTool on ~20,000 runs takes long; set TRUE for the final analysis
B_BOOT <- 1000
FACTORS <- c(WP_FACTORS$b2, SP_FACTORS$b2)

# ---- 1. residual diagnostics -----------------------------------------------------------------------------------------
mm <- readRDS(file.path(DIR_DAT, "04_b2_lmer_med_abs.rds"))
b2[, `:=`(fitted = fitted(mm), resid = resid(mm))]
p1 <- ggplot(b2, aes(sample = resid)) + stat_qq(size = 0.3, alpha = 0.4, colour = PAL[1]) + stat_qq_line(colour = "#444444") +
  facet_wrap(~stratum, scales = "free") + labs(x = "theoretical quantile", y = "residual (log10)", title = "QQ plots of the mixed-model residuals")
p2 <- ggplot(b2, aes(fitted, resid)) + geom_point(size = 0.2, alpha = 0.2, colour = PAL[1]) +
  geom_smooth(method = "loess", formula = y ~ x, se = FALSE, colour = PAL[2], linewidth = 0.5, span = 0.3) +
  labs(x = "fitted (log10 median |e|)", y = "residual", title = "Residuals versus fitted")
save_fig(p1, "08_b2_residual_qq", w = 18, h = 12)
save_fig(p2, "08_b2_residual_vs_fitted", w = 14, h = 9)
save_tab(b2[, .(resid_sd = sd(resid), runs = .N), by = .(texture, noise)], "08_b2_residual_sd_by_stratum")

# ---- 2. screening without the failure regime -------------------------------------------------------------------------
d <- b2[!(texture == "beam_nat" & noise == "2")]
fit <- aov(as.formula(paste("l_med_abs ~ (", paste(FACTORS, collapse = " + "), ")^3 +", ERR$b2)), data = d)
tab_wo <- splitplot_table(fit)
save_tab(tab_wo, "08_b2_anova_screen_without_DSC0083_noise2")
full <- fread(file.path(DIR_TAB, "04_b2_anova_screen_l_med_abs.csv"))
cmp <- merge(full[term != "Residuals", .(term, eta2G_all = eta2G)], tab_wo[term != "Residuals", .(term, eta2G_without = eta2G)],
             by = "term", all = TRUE)
cmp[, `:=`(rank_all = frank(-eta2G_all, na.last = "keep"), rank_without = frank(-eta2G_without, na.last = "keep"))]
save_tab(cmp[order(rank_all)], "08_b2_eta2_with_without_failure_regime")
p <- ggplot(cmp, aes(eta2G_all, eta2G_without)) + geom_abline(linetype = "dashed", colour = "#999999") +
  geom_point(size = 1, colour = PAL[1]) + geom_text(data = cmp[pmax(eta2G_all, eta2G_without) > 0.05], aes(label = term),
                                                    size = 2, hjust = -0.05, vjust = 0) +
  scale_x_log10() + scale_y_log10() + labs(x = "generalised eta^2, all runs", y = "without beam_nat (C3) / sigma 2",
                                           title = "Sensitivity of the effect sizes to the failure regime")
save_fig(p, "08_b2_eta2_sensitivity", w = 16, h = 14)

# ---- 3. effect ranking for median, p95 and rmse ---------------------------------------------------------------------
er <- fread(file.path(DIR_TAB, "04_b2_eta2_by_response.csv"))
er[, `:=`(rank_med = frank(-l_med_abs), rank_p95 = frank(-l_p95_abs), rank_rmse = frank(-l_rmse))]
save_tab(er[order(rank_med)], "08_b2_eta2_rank_by_response")
save_tab(data.table(pair = c("median-p95", "median-rmse"),
                    spearman = c(cor(er$l_med_abs, er$l_p95_abs, method = "spearman", use = "complete"),
                                 cor(er$l_med_abs, er$l_rmse, method = "spearman", use = "complete"))),
         "08_b2_eta2_rank_correlation")

# ---- 4. aligned rank transform ANOVA (sub-plot factors, pair as random effect) --------------------------------------
if (RUN_ART && requireNamespace("ARTool", quietly = TRUE)) {
  library(ARTool)
  m <- art(med_abs ~ approach * interp * size + (1 | pair_id), data = b2)
  save_tab(as.data.table(anova(m)), "08_b2_art_anova")
}

# ---- 5. cluster bootstrap over realisations (resample the 5 replicates within each texture) -------------------------
set.seed(2026)
key_ratios <- function(d) {
  g <- function(expr) d[eval(expr), gmean(med_abs)]
  c(B5_vs_B3 = g(quote(interp == "B5")) / g(quote(interp == "B3")),
    B3_vs_BL = g(quote(interp == "B3")) / g(quote(interp == "BL")),
    GN_vs_LM = g(quote(optimizer == "GN")) / g(quote(optimizer == "LM")),
    SSD_vs_ZNSSD = g(quote(criterion == "SSD")) / g(quote(criterion == "ZNSSD")),
    SS2_vs_SS1_17px = g(quote(approach == "SS2" & size == "17")) / g(quote(approach == "SS1" & size == "17")),
    SS2_vs_SS1_65px = g(quote(approach == "SS2" & size == "65")) / g(quote(approach == "SS1" & size == "65")),
    FF_vs_SS1_17px = g(quote(approach == "FF" & size == "17")) / g(quote(approach == "SS1" & size == "17")),
    FF_vs_SS1_65px = g(quote(approach == "FF" & size == "65")) / g(quote(approach == "SS1" & size == "65")))
}
reals <- unique(b2[, .(texture, realisation)])
idx <- split(seq_len(nrow(b2)), b2$realisation)
est <- key_ratios(b2)
boot <- replicate(B_BOOT, {
  pick <- reals[, .(realisation = sample(as.character(realisation), .N, replace = TRUE)), by = texture]$realisation
  key_ratios(b2[unlist(idx[pick], use.names = FALSE)])
})
bt <- data.table(ratio = names(est), estimate = est, lo95 = apply(boot, 1, quantile, 0.025), hi95 = apply(boot, 1, quantile, 0.975))
save_tab(bt, "08_b2_bootstrap_key_ratios")
print(bt)
log_msg("08_sensitivity done")
