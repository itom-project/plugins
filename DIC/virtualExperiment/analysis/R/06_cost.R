# =====================================================================================================================
# 06_cost.R - computing time and cost-accuracy trade-off (plan 6.6, RQ6)
#
# Times are wall times of the DIC call on one PC (OpenMP); only ratios are interpreted.
# =====================================================================================================================
source("00_setup.R")
D <- readRDS(file.path(DIR_DAT, "phaseC.rds"))
b2 <- D$b2

# ---- 1. split-plot ANOVA of log10(time) -----------------------------------------------------------------------------
fit <- aov(as.formula(paste("l_time_s ~ (", paste(c(WP_FACTORS$b2, SP_FACTORS$b2), collapse = " + "), ")^2 +", ERR$b2)), data = b2)
tab <- splitplot_table(fit)
save_tab(tab, "06_b2_anova_time")
save_fig(eta_chart(tab, "Block 2 - generalised eta^2, log10 time"), "06_b2_eta2_time", w = 16, h = 12)
save_tab(b2[, .(gm_time_s = gmean(time_s), gm_time_per_point_ms = 1000 * gmean(time_s / n_pts), runs = .N),
            by = .(approach, interp, optimizer, criterion, size)][order(approach, interp, optimizer, criterion, size)],
         "06_b2_time_by_configuration")

# ---- 2. Pareto fronts per image condition --------------------------------------------------------------------------
# per condition (texture x load x level x noise) and configuration: geometric means over the 5 replicates
cc <- b2[, .(err = gmean(med_abs), p95 = gmean(p95_abs), time = gmean(time_s)), by = .(condition, texture, load, level, noise, config,
                                                                                         approach, interp, optimizer, criterion, size)]
pareto <- function(err, time) {
  o <- order(time, err)
  best <- Inf
  keep <- logical(length(err))
  for (i in o) if (err[i] < best) { keep[i] <- TRUE; best <- err[i] }
  keep
}
cc[, on_front := pareto(err, time), by = condition]
save_tab(cc[order(condition, time)], "06_b2_pareto_all_conditions")
freq <- cc[, .(conditions_on_front = sum(on_front), share = mean(on_front)), by = .(config, approach, interp, optimizer, criterion, size)]
save_tab(freq[order(-conditions_on_front)], "06_b2_pareto_frequency")

for (nz in levels(b2$noise)) {
  d <- cc[noise == nz]
  p <- ggplot(d, aes(time, err)) +
    geom_point(aes(colour = approach, shape = interp), size = 1.2, alpha = 0.5) +
    geom_step(data = d[on_front == TRUE][order(time)], aes(group = condition), direction = "hv", colour = "#444444", linewidth = 0.3) +
    geom_point(data = d[on_front == TRUE], aes(colour = approach, shape = interp), size = 2) +
    facet_grid(texture ~ load + level, scales = "free", labeller = label_both) + scale_x_log10() + scale_y_log10() +
    scale_colour_fixed(labels = LAB$approach) +
    labs(x = "time per run (s, geometric mean)", y = "median |e| (px, geometric mean)", colour = NULL, shape = NULL,
         title = sprintf("Block 2 - cost-accuracy trade-off, noise sigma = %s (line: Pareto front)", nz))
  save_fig(p, paste0("06_b2_pareto_noise", nz), w = 26, h = 15)
}
log_msg("06_cost done")
