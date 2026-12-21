# =====================================================================================================================
# 05_robustness.R - convergence, gross errors, iterations (plan 6.5)
#
# Run-level indicators:
#   converged = all points of the run converged (FF: the global solve converged)
#   gross     = at least one point with |e| > 0.1 px
# Models: bias-reduced logistic regression (brglm2) with the main effects and the key two-way interactions - robust
# against quasi-separation (cells without any event). The realisations / pairs enter through cluster-robust
# reporting only (descriptive tables per realisation); a logistic GLMM (glmer) is attempted as a check.
# =====================================================================================================================
source("00_setup.R")
D <- readRDS(file.path(DIR_DAT, "phaseC.rds"))
b2 <- D$b2
b1 <- D$b1

# ---- 1. descriptive tables ------------------------------------------------------------------------------------------
tab_rate <- function(d, by) d[, .(runs = .N, share_converged = mean(converged), mean_conv_frac = mean(conv_frac),
                                  share_gross = mean(gross), mean_frac_gt_0p1 = mean(frac_gt_0p1),
                                  mean_frac_gt_0p5 = mean(frac_gt_0p5), mean_iter = mean(iter_mean)), by = by][order(get(by[1]))]
save_tab(tab_rate(b2, c("approach", "interp", "optimizer")), "05_b2_convergence_by_approach_interp_optimizer")
save_tab(tab_rate(b2, c("texture", "noise", "approach")), "05_b2_robustness_by_texture_noise_approach")
save_tab(tab_rate(b2, c("texture", "noise", "size", "approach")), "05_b2_robustness_by_texture_noise_size_approach")
save_tab(tab_rate(b1, c("texture", "noise", "approach", "interp")), "05_b1_robustness_by_texture_noise_approach_interp")

p <- ggplot(b2[, .(conv = mean(conv_frac)), by = .(approach, interp, optimizer, noise)],
            aes(interp, conv, colour = optimizer, group = optimizer)) +
  geom_line(linewidth = 0.6) + geom_point(size = 1.5) + facet_grid(noise ~ approach, labeller = labeller(approach = LAB$approach, noise = label_both)) +
  scale_colour_fixed() + scale_y_continuous(labels = scales::percent) +
  labs(x = "interpolation", y = "converged points (mean share)", colour = NULL, title = "Block 2 - convergence")
save_fig(p, "05_b2_convergence", w = 18, h = 10)

p <- ggplot(b2[, .(g = mean(frac_gt_0p1)), by = .(texture, noise, approach, size)], aes(size, g, colour = approach, group = approach)) +
  geom_line(linewidth = 0.6) + geom_point(size = 1.5) + facet_grid(noise ~ texture, labeller = label_both) +
  scale_colour_fixed(labels = LAB$approach) + scale_y_continuous(labels = scales::percent) +
  labs(x = "subset / cell size (px)", y = "points with |e| > 0.1 px", colour = NULL, title = "Block 2 - gross errors")
save_fig(p, "05_b2_gross_errors", w = 18, h = 10)

# ---- 2. bias-reduced logistic models ---------------------------------------------------------------------------------
library(brglm2)
fit_br <- function(resp, d, rhs) {
  f <- as.formula(paste(resp, "~", rhs))
  m <- glm(f, family = binomial, data = d, method = "brglmFit")
  co <- as.data.table(summary(m)$coefficients, keep.rownames = "term")
  setnames(co, c("term", "estimate", "se", "z", "p"))
  co[, odds_ratio := exp(estimate)]
  co
}
rhs_conv <- "texture * noise + load + level + approach * interp * optimizer + criterion + size"
save_tab(fit_br("converged", b2, rhs_conv), "05_b2_brglm_converged")
# gross errors occur almost only with noise: model within the noisy runs
rhs_gross <- "texture + load + level + approach * size + interp + optimizer + criterion"
save_tab(fit_br("gross", b2[noise == "2"], rhs_gross), "05_b2_brglm_gross_noise2")

# ---- 3. check: logistic GLMM with random intercepts (may fail / be singular with separation) ------------------------
g <- try(glmer(converged ~ texture + noise + load + level + approach + interp * optimizer + criterion + size +
                 (1 | realisation) + (1 | pair_id), family = binomial, data = b2,
               control = glmerControl(optimizer = "bobyqa", calc.derivs = FALSE)), silent = TRUE)
if (!inherits(g, "try-error")) {
  co <- as.data.table(summary(g)$coefficients, keep.rownames = "term")
  save_tab(co, "05_b2_glmer_converged")
} else log_msg("glmer for convergence failed: %s", conditionMessage(attr(g, "condition")))

# ---- 4. iterations (log10) in the split-plot ANOVA ------------------------------------------------------------------
fit <- aov(as.formula(paste("l_iter_mean ~ (", paste(c(WP_FACTORS$b2, SP_FACTORS$b2), collapse = " + "), ")^2 +", ERR$b2)), data = b2)
tab <- splitplot_table(fit)
save_tab(tab, "05_b2_anova_iterations")
save_fig(eta_chart(tab, "Block 2 - generalised eta^2, log10 iterations"), "05_b2_eta2_iterations", w = 16, h = 12)
log_msg("05_robustness done")
