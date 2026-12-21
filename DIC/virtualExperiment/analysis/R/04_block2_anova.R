# =====================================================================================================================
# 04_block2_anova.R - block 2: split-plot ANOVA (screening), mixed model, contrasts, equivalence (plan 6.3, 6.4)
# =====================================================================================================================
source("00_setup.R")
D <- readRDS(file.path(DIR_DAT, "phaseC.rds"))
b2 <- D$b2
RUN_GLMMTMB <- FALSE      # heteroscedastic variant (dispersion per texture x noise), slow - set TRUE when needed
ETA_MIN <- 0.01           # screening criterion for the mixed model (generalised eta^2)

FACTORS <- c(WP_FACTORS$b2, SP_FACTORS$b2)
screen_formula <- function(resp) as.formula(paste(resp, "~ (", paste(FACTORS, collapse = " + "), ")^3 +", ERR$b2))

# ---- 1. screening split-plot ANOVA (main effects + all interactions up to order 3) ----------------------------------
tabs <- list()
for (resp in c("l_med_abs", "l_p95_abs", "l_rmse")) {
  log_msg("screening ANOVA %s", resp)
  fit <- aov(screen_formula(resp), data = b2)
  tab <- splitplot_table(fit)
  tabs[[resp]] <- tab
  save_tab(tab, paste0("04_b2_anova_screen_", resp))
  save_fig(eta_chart(tab, paste("Block 2 - generalised eta^2,", resp), n = 30), paste0("04_b2_eta2_", resp), w = 16, h = 15)
}
cmp <- Reduce(function(a, b) merge(a, b, by = "term", all = TRUE),
              lapply(names(tabs), function(r) tabs[[r]][term != "Residuals", .(term, x = eta2G)][, setnames(.SD, "x", r)]))
save_tab(cmp[order(-l_med_abs)], "04_b2_eta2_by_response")
# pooled higher-order terms: size of the within residual relative to the total (should be small)
save_tab(tabs$l_med_abs[term == "Residuals"], "04_b2_anova_screen_residuals")

# ---- 2. mixed model with the retained terms --------------------------------------------------------------------------
# retained: eta2G >= ETA_MIN in the median-error screening, plus terms needed for the planned contrasts (RQ2-RQ4)
FORCE <- c("approach:size:load:level", "approach:size:texture:noise", "optimizer:interp:approach",
           "criterion:interp:approach", "criterion:noise:texture", "interp:approach:noise")
ret <- tabs$l_med_abs[term != "Residuals" & eta2G >= ETA_MIN, term]
terms <- hierarchical_terms(c(FACTORS, ret, FORCE), ref = FACTORS)
log_msg("mixed model: %d fixed-effect terms (%d retained by eta2G >= %.2f, %d forced)", length(terms), length(ret), ETA_MIN, length(FORCE))
norm <- function(x) hierarchical_terms(x, ref = FACTORS)[lengths(strsplit(hierarchical_terms(x, ref = FACTORS), ":")) == max(lengths(strsplit(x, ":")))]
save_tab(data.table(term = terms, retained = terms %in% unlist(lapply(ret, norm)), forced = terms %in% unlist(lapply(FORCE, norm))),
         "04_b2_mixed_model_terms")
fml <- as.formula(paste("l_med_abs ~", paste(terms, collapse = " + "), "+ (1 | realisation) + (1 | pair_id)"))
t0 <- Sys.time()
mm <- lmer(fml, data = b2, REML = TRUE, control = lmerControl(calc.derivs = FALSE))
log_msg("lmer fitted in %.0f s", as.numeric(difftime(Sys.time(), t0, units = "secs")))
saveRDS(mm, file.path(DIR_DAT, "04_b2_lmer_med_abs.rds"))

vc <- as.data.table(VarCorr(mm))[, .(component = grp, variance = vcov, sd = sdcor)]
vc[, share := variance / sum(variance)]
save_tab(vc, "04_b2_variance_components")
an <- as.data.table(anova(mm, type = 3, ddf = "Satterthwaite"), keep.rownames = "term")
save_tab(an[order(-`F value`)], "04_b2_mixed_model_anova")

# ---- 3. planned contrasts as ratios (plan 6.3) ----------------------------------------------------------------------
# emmeans on the log10 scale; ratio = 10^estimate. Bonferroni adjustment within each family (by-group) for p-values AND CIs
# (Holm applies to p-values only; emmeans silently switched the CIs to Bonferroni -> now explicit, same for all contrasts).
contr_out <- function(spec, by = NULL, name, method = "pairwise", adjust = "bonferroni") {
  e <- emmeans(mm, spec, by = by)
  r <- ratio_table(contrast(e, method = method, adjust = adjust))
  save_tab(r, paste0("04_b2_contrast_", name))
  r
}
c_interp      <- contr_out(~ interp, by = "approach", name = "interp_by_approach", method = "consec")
c_interp_n    <- contr_out(~ interp, by = c("approach", "noise"), name = "interp_by_approach_noise", method = "consec")
c_approach    <- contr_out(~ approach, by = c("size", "load", "level"), name = "approach_by_size_load_level")
c_approach_tn <- contr_out(~ approach, by = c("size", "texture", "noise"), name = "approach_by_size_texture_noise")
c_size        <- contr_out(~ size, by = c("approach", "load", "level"), name = "size_by_approach_load_level", method = "consec")
c_texture     <- contr_out(~ texture, by = "noise", name = "texture_by_noise", method = "trt.vs.ctrl")

# overview figure: approach ratios relative to subset affine (SS1)
e <- emmeans(mm, ~ approach | size * load * level)
r <- ratio_table(contrast(e, method = "trt.vs.ctrl", ref = 1, adjust = "bonferroni"))
p <- ggplot(r, aes(size, ratio, colour = contrast, group = contrast)) +
  geom_hline(yintercept = 1, colour = "#999999") +
  annotate("rect", xmin = -Inf, xmax = Inf, ymin = 1 / REL_RATIO, ymax = REL_RATIO, alpha = 0.12, fill = "#999999") +
  geom_point(position = position_dodge(0.3), size = 1.6) +
  geom_errorbar(aes(ymin = ratio_lo, ymax = ratio_hi), width = 0.15, position = position_dodge(0.3)) +
  facet_grid(level ~ load, labeller = label_both) + scale_y_log10() + scale_colour_fixed() +
  labs(x = "subset / cell size (px)", y = "error ratio vs. subset affine (95 % CI)", colour = NULL,
       title = "Block 2 - approach effect (median error ratio); grey band = +/-10 % relevance threshold")
save_fig(p, "04_b2_approach_ratios", w = 18, h = 11)

# ---- 4. equivalence tests (TOST, +/-10 %) for optimizer and criterion (plan 6.4) ------------------------------------
tost <- function(spec, by, name) {
  e <- emmeans(mm, spec, by = by)
  ct <- pairs(e, adjust = "none")   # two levels per comparison: one contrast per by-group, no adjustment needed
  t <- as.data.table(test(ct, delta = REL_LOG10, side = "equivalence"))
  ci <- as.data.table(confint(ct, level = 0.90))
  lc <- grep("lower|LCL", names(ci), value = TRUE)[1]; uc <- grep("upper|UCL", names(ci), value = TRUE)[1]
  t[, `:=`(ratio = 10^estimate, ratio_lo90 = 10^ci[[lc]], ratio_hi90 = 10^ci[[uc]])]
  t[, equivalent := ratio_lo90 > 1 / REL_RATIO & ratio_hi90 < REL_RATIO]
  save_tab(t, paste0("04_b2_equivalence_", name))
  t
}
eq_opt     <- tost(~ optimizer, NULL, "optimizer_overall")
eq_opt_ia  <- tost(~ optimizer, c("interp", "approach"), "optimizer_by_interp_approach")
eq_crit    <- tost(~ criterion, NULL, "criterion_overall")
eq_crit_ia <- tost(~ criterion, c("interp", "approach"), "criterion_by_interp_approach")
eq_crit_tn <- tost(~ criterion, c("texture", "noise"), "criterion_by_texture_noise")
print(eq_opt_ia[, .(interp, approach, ratio, ratio_lo90, ratio_hi90, equivalent)])
print(eq_crit_tn[, .(texture, noise, ratio, ratio_lo90, ratio_hi90, equivalent)])

# ---- 5. optional: heteroscedastic mixed model (residual variance per texture x noise) -------------------------------
if (RUN_GLMMTMB) {
  library(glmmTMB)
  g0 <- glmmTMB(fml, data = b2, REML = TRUE)
  g1 <- glmmTMB(fml, dispformula = ~ texture * noise, data = b2, REML = TRUE)
  save_tab(data.table(model = c("homoscedastic", "dispersion ~ texture*noise"), AIC = c(AIC(g0), AIC(g1))), "04_b2_glmmtmb_aic")
  saveRDS(g1, file.path(DIR_DAT, "04_b2_glmmtmb_hetero.rds"))
}
log_msg("04_block2_anova done")
