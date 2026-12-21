# =====================================================================================================================
# 02_descriptive.R - descriptive tables, main-effect and interaction plots (plan 6.2)
#
# Means are geometric means (mean on the log10 scale). Confidence intervals use the realisation (texture replicate)
# as unit: the runs are first averaged per realisation and factor level, then a t interval over the realisations is
# formed - this respects the split-plot structure (runs on the same images are not independent).
# =====================================================================================================================
source("00_setup.R")
D <- readRDS(file.path(DIR_DAT, "phaseC.rds"))
b1 <- D$b1[excl_log == FALSE]
b2 <- D$b2

#' level means of a log10 response with CI over realisations
level_means <- function(d, by, resp = "l_med_abs") {
  r <- d[, .(y = mean(get(resp), na.rm = TRUE)), by = c(by, "realisation")]
  m <- r[, .(mean = mean(y), se = sd(y) / sqrt(.N), n = .N), by = by][
    , `:=`(lo = mean - qt(0.975, n - 1) * se, hi = mean + qt(0.975, n - 1) * se)]
  setorderv(m, by)[]
}

#' main-effect plot (one panel per factor) on the log10 scale, labels back-transformed
main_effect_plot <- function(d, factors, resp, ylab, title) {
  m <- rbindlist(lapply(factors, function(f) {
    x <- level_means(d, f, resp)
    setnames(x, f, "level")
    x[, `:=`(factor = f, level = as.character(level))]
  }))
  m[, factor := factor(factor, levels = factors)]
  m[, level := factor(level, levels = unique(level))]
  ggplot(m, aes(level, 10^mean, group = 1)) +
    geom_line(colour = PAL[1], linewidth = 0.6) + geom_point(colour = PAL[1], size = 1.6) +
    geom_errorbar(aes(ymin = 10^lo, ymax = 10^hi), width = 0.15, colour = PAL[1]) +
    facet_wrap(~factor, scales = "free_x", nrow = 1) + scale_y_log10() +
    labs(x = NULL, y = ylab, title = title) + theme(axis.text.x = element_text(angle = 35, hjust = 1))
}

# ---- tables ---------------------------------------------------------------------------------------------------------
resp_tab <- function(d, by) {
  d[, .(runs = .N, gm_med_abs = gmean(med_abs), gm_p95 = gmean(p95_abs), gm_rmse = gmean(rmse),
        mean_bias_x = mean(bias_x), gm_sd_xy = gmean(sd_xy), share_converged = mean(converged),
        share_gross = mean(gross), mean_iter = mean(iter_mean), gm_time_s = gmean(time_s)), by = by][order(get(by[1]))]
}
for (f in c(WP_FACTORS$b2, SP_FACTORS$b2)) save_tab(resp_tab(b2, f), paste0("02_b2_by_", f))
for (f in c(WP_FACTORS$b1, SP_FACTORS$b1)) save_tab(resp_tab(b1, f), paste0("02_b1_by_", f))
save_tab(resp_tab(b2, c("texture", "noise")), "02_b2_by_texture_noise")
save_tab(resp_tab(b2, c("approach", "size", "load", "level")), "02_b2_by_approach_size_load_level")
save_tab(resp_tab(b2, c("interp", "optimizer")), "02_b2_by_interp_optimizer")
save_tab(resp_tab(b2, c("approach", "interp", "noise")), "02_b2_by_approach_interp_noise")

# ---- main-effect plots ----------------------------------------------------------------------------------------------
p <- main_effect_plot(b2, c(WP_FACTORS$b2, SP_FACTORS$b2), "l_med_abs", "median |e| (px, geometric mean)",
                      "Block 2 - main effects on the median error (95 % CI over realisations)")
save_fig(p, "02_b2_main_effects_med_abs", w = 26, h = 8)
p <- main_effect_plot(b2, c(WP_FACTORS$b2, SP_FACTORS$b2), "l_p95_abs", "p95 |e| (px)", "Block 2 - main effects on the 95 % error")
save_fig(p, "02_b2_main_effects_p95", w = 26, h = 8)
p <- main_effect_plot(b2, SP_FACTORS$b2, "l_time_s", "time per run (s)", "Block 2 - main effects on the computing time")
save_fig(p, "02_b2_main_effects_time", w = 18, h = 8)
p <- main_effect_plot(b1, c(WP_FACTORS$b1, SP_FACTORS$b1), "l_med_abs", "median |e| (px)",
                      "Block 1 - main effects on the median error (without the exact zero runs)")
save_fig(p, "02_b1_main_effects_med_abs", w = 22, h = 8)

# ---- interaction plots ----------------------------------------------------------------------------------------------
# (a) approach x size by load x level (RQ2)
m <- level_means(b2, c("approach", "size", "load", "level"))
p <- ggplot(m, aes(size, 10^mean, colour = approach, group = approach)) +
  geom_line(linewidth = 0.6) + geom_point(size = 1.5) + geom_errorbar(aes(ymin = 10^lo, ymax = 10^hi), width = 0.1) +
  facet_grid(level ~ load, labeller = label_both) + scale_y_log10() +
  scale_colour_fixed(labels = LAB$approach) + labs(x = "subset / cell size (px)", y = "median |e| (px)", colour = NULL,
                                                   title = "Approach x size x load x level")
save_fig(p, "02_b2_int_approach_size_load_level", w = 18, h = 11)

# (b) the same by texture x noise (RQ4)
m <- level_means(b2, c("approach", "size", "texture", "noise"))
p <- ggplot(m, aes(size, 10^mean, colour = approach, group = approach)) +
  geom_line(linewidth = 0.6) + geom_point(size = 1.5) + geom_errorbar(aes(ymin = 10^lo, ymax = 10^hi), width = 0.1) +
  facet_grid(noise ~ texture, labeller = label_both, scales = "free_y") + scale_y_log10() +
  scale_colour_fixed(labels = LAB$approach) + labs(x = "subset / cell size (px)", y = "median |e| (px)", colour = NULL,
                                                   title = "Approach x size by texture and noise")
save_fig(p, "02_b2_int_approach_size_texture_noise", w = 18, h = 11)

# (c) interpolation x approach x noise
m <- level_means(b2, c("interp", "approach", "noise", "texture"))
p <- ggplot(m, aes(interp, 10^mean, colour = approach, group = approach)) +
  geom_line(linewidth = 0.6) + geom_point(size = 1.5) + geom_errorbar(aes(ymin = 10^lo, ymax = 10^hi), width = 0.1) +
  facet_grid(noise ~ texture, labeller = label_both, scales = "free_y") + scale_y_log10() +
  scale_colour_fixed(labels = LAB$approach) + labs(x = "interpolation", y = "median |e| (px)", colour = NULL,
                                                   title = "Interpolation x approach by texture and noise")
save_fig(p, "02_b2_int_interp_approach_texture_noise", w = 18, h = 11)

# (d) optimizer x interpolation: error, iterations, time (RQ3)
mk <- function(resp, ylab) {
  m <- level_means(b2, c("optimizer", "interp", "approach"), resp)
  ggplot(m, aes(interp, 10^mean, colour = optimizer, group = optimizer)) +
    geom_line(linewidth = 0.6) + geom_point(size = 1.5) + geom_errorbar(aes(ymin = 10^lo, ymax = 10^hi), width = 0.1) +
    facet_wrap(~approach, labeller = as_labeller(LAB$approach)) + scale_y_log10() + scale_colour_fixed() +
    labs(x = NULL, y = ylab, colour = NULL)
}
p <- (mk("l_med_abs", "median |e| (px)") / mk("l_iter_mean", "iterations") / mk("l_time_s", "time (s)")) +
  plot_annotation(title = "Optimizer x interpolation x approach") + plot_layout(guides = "collect") &
  theme(legend.position = "bottom")
save_fig(p, "02_b2_int_optimizer_interp", w = 18, h = 18)

# (e) criterion x noise x texture
m <- level_means(b2, c("criterion", "noise", "texture"))
p <- ggplot(m, aes(noise, 10^mean, colour = criterion, group = criterion)) +
  geom_line(linewidth = 0.6) + geom_point(size = 1.5) + geom_errorbar(aes(ymin = 10^lo, ymax = 10^hi), width = 0.1) +
  facet_wrap(~texture, scales = "free_y") + scale_y_log10() + scale_colour_fixed() +
  labs(x = "noise sigma (grey values)", y = "median |e| (px)", colour = NULL, title = "Criterion x noise x texture")
save_fig(p, "02_b2_int_criterion_noise_texture", w = 18, h = 8)

# ---- heat map of the cell means --------------------------------------------------------------------------------------
m <- b2[, .(gm = gmean(med_abs)), by = .(texture, noise, load, level, approach, size)]
p <- ggplot(m, aes(interaction(size, approach, sep = " "), interaction(level, load, sep = " "), fill = log10(gm))) +
  geom_tile(colour = "white", linewidth = 0.3) + geom_text(aes(label = formatC(gm, format = "g", digits = 2)), size = 1.8) +
  facet_grid(noise ~ texture, labeller = label_both) +
  scale_fill_gradient(low = "#e8f1fb", high = "#0b3c74", name = "log10 median |e|") +
  labs(x = "size / approach", y = "level / load", title = "Geometric mean of the median error per cell") +
  theme(axis.text.x = element_text(angle = 90, hjust = 1, vjust = 0.5, size = 6), axis.text.y = element_text(size = 6))
save_fig(p, "02_b2_heatmap_cells", w = 26, h = 16)

# ---- distributions per stratum ---------------------------------------------------------------------------------------
p <- ggplot(b2, aes(approach, med_abs, fill = approach)) + geom_boxplot(outlier.size = 0.3, linewidth = 0.3) +
  facet_grid(noise ~ texture, labeller = label_both) + scale_y_log10() + scale_fill_fixed(labels = LAB$approach) +
  labs(x = NULL, y = "median |e| per run (px)", fill = NULL, title = "Distribution of the run errors per texture x noise stratum")
save_fig(p, "02_b2_distribution_strata", w = 18, h = 11)

log_msg("02_descriptive done: tables in %s, figures in %s", DIR_TAB, DIR_FIG)
