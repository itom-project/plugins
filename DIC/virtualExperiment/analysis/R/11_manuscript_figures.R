# =====================================================================================================================
# 11_manuscript_figures.R - publication figures for the revised manuscript (MST: 17 cm double / 8.5 cm single column)
#
# Inputs (camera-model run, output_cam<SUFFIX>): tables of scripts 03, 04, 06, 09, 10; data/phaseC.rds;
#         data/distribution_block2.csv; star/results/star_metrics.csv; manuscript_figures/inputs/star_ratio_binned.csv
# Output: analysis/manuscript_figures/Fig*.pdf (vector) + .png (300 dpi); numbers = figure numbers in the paper
#         (Fig01-Fig09), FigS* = supplementary material. Run with a UTF-8 locale (otherwise σ and × are lost).
# Figures 1 (image formation) and 3 (design schematic) are drawn by 11_manuscript_figures_schematics.py.
#
# Colour rules (validated with the dataviz palette checker):
#   approach  : categorical  SS1 #257de0, SS2 #f47230, FF #00b894, FFh #f2a600 (+ shapes as secondary encoding)
#   interp    : ordinal blue ramp BL -> B7 (#84b9f3, #338ced, #1b64be, #0e3d7e)
#   generator : plugin (spline-generated) #f47230, camera model #257de0
#   stratum   : whole plot (image) #257de0, sub-plot (algorithm) #f47230, residual grey
# =====================================================================================================================
suppressPackageStartupMessages({ library(data.table); library(ggplot2); library(patchwork) })

BASE <- Sys.getenv("PHASEC_DIR", "F:/DIC/phaseC_2026")
SUFFIX <- Sys.getenv("PHASEC_SUFFIX", "_all")     # data set, see 00_setup.R
TAB  <- file.path(BASE, "analysis", paste0("output_cam", SUFFIX), "tables")
DAT  <- file.path(BASE, "analysis", paste0("output_cam", SUFFIX), "data")
STAR <- file.path(BASE, "star", "results")
FIG  <- file.path(BASE, "analysis", "manuscript_figures")
INP  <- file.path(FIG, "inputs")
dir.create(FIG, showWarnings = FALSE, recursive = TRUE)
rd <- function(f, dir = TAB) fread(file.path(dir, f))

# ---- style -------------------------------------------------------------------------------------------------------------
C_APP <- c(SS1 = "#257de0", SS2 = "#f47230", FF = "#00b894", FFh = "#f2a600")
S_APP <- c(SS1 = 16, SS2 = 17, FF = 15, FFh = 18)
L_APP <- c(SS1 = "subset affine", SS2 = "subset quadratic", FF = "global Q4", FFh = "global Q4, mid-element")
C_INT <- c(BL = "#84b9f3", B3 = "#338ced", B5 = "#1b64be", B7 = "#0e3d7e")
L_INT <- c(BL = "bilinear", B3 = "B-spline 3", B5 = "B-spline 5", B7 = "B-spline 7")
C_GEN <- c(plugin = "#f47230", camera = "#257de0")
L_GEN <- c(plugin = "spline-generated images", camera = "camera-model images")
L_TEX <- c(speckle = "speckle (S)", DSC_0012 = "concrete 1 (C1)", DSC_0083 = "concrete 2 (C2)", beam_nat = "concrete 3 (C3)", beam_led = "concrete 4 (C4)")
INK <- "#191919"; INK2 <- "#555555"; GRID <- "#e9e9e9"

theme_set(theme_minimal(base_size = 9) +
  theme(panel.grid.minor = element_blank(), panel.grid.major = element_line(colour = GRID, linewidth = 0.25),
        axis.line = element_line(colour = "#9a9a9a", linewidth = 0.3), axis.ticks = element_line(colour = "#9a9a9a", linewidth = 0.25),
        axis.text = element_text(colour = INK2, size = 8), axis.title = element_text(colour = INK, size = 9),
        strip.text = element_text(colour = INK, face = "bold", hjust = 0, size = 8.5),
        legend.position = "bottom", legend.text = element_text(size = 8, colour = INK), legend.title = element_text(size = 8, colour = INK2),
        legend.key.size = unit(3.2, "mm"), legend.margin = margin(0, 0, 0, 0), legend.box.spacing = unit(1.5, "mm"),
        plot.tag = element_text(size = 10), plot.margin = margin(3, 4, 3, 3),
        panel.spacing = unit(3, "mm")))

save_fig <- function(p, name, w = 15, h = 10) {
  ggsave(file.path(FIG, paste0(name, ".pdf")), p, width = w, height = h, units = "cm", device = cairo_pdf)
  ggsave(file.path(FIG, paste0(name, ".png")), p, width = w, height = h, units = "cm", dpi = 300, bg = "white")
  cat("written", name, "\n")
}
log_breaks <- function(lo, hi) { b <- as.vector(outer(c(1, 2, 5), 10^(-6:3))); b[b >= lo * 0.999 & b <= hi * 1.001] }
pct <- function(x) sprintf("%.0f %%", 100 * x)

# =====================================================================================================================
# Figure 2 - verification against the DIC Challenge 2.0 star images
# =====================================================================================================================
rb <- rd("star_ratio_binned.csv", INP)[size == 33]
rb[, approach := factor(approach, names(C_APP))]
p02a <- ggplot(rb, aes(lam, colour = approach)) +
  geom_hline(yintercept = 1, colour = "#cfcfcf", linewidth = 0.3) +
  geom_hline(yintercept = 0.9, linetype = "dotted", colour = "#9a9a9a", linewidth = 0.3) +
  geom_line(data = rb[set == "Star1"], aes(y = theory), linetype = "22", linewidth = 0.35, colour = INK2) +
  geom_point(data = rb[set == "Star1"], aes(y = ratio_bin, shape = approach), size = 0.7, alpha = 0.55) +
  geom_line(data = rb[set == "synStar1c"], aes(y = fit), linewidth = 0.6) +
  facet_wrap(~approach, nrow = 1, labeller = as_labeller(c(SS1 = "affine subset", SS2 = "quadratic subset", FF = "Q4, node on peak", FFh = "Q4, mid-element"))) +
  scale_colour_manual(values = C_APP, guide = "none") + scale_shape_manual(values = S_APP, guide = "none") +
  coord_cartesian(xlim = c(10, 150), ylim = c(-0.1, 1.45)) +
  labs(x = "period of the star pattern (px)", y = "amplitude ratio v / A")
ms <- rd("star_metrics.csv", STAR)[interp == "B3" & set %in% c("Star2", "Star5", "synStar2c") & is.finite(noise_floor)]
ms[, `:=`(approach = factor(approach, names(C_APP)),
          set = factor(set, c("Star2", "Star5", "synStar2c"), c("Star2 (official)", "Star5 (official)", "synthetic, calibrated")))]
p02b <- ggplot(ms, aes(size, noise_floor, colour = approach, shape = approach, linetype = set)) +
  geom_line(linewidth = 0.4) + geom_point(size = 1.1) +
  scale_x_log10(breaks = c(9, 17, 33, 65)) + scale_y_log10(breaks = log_breaks(1e-3, 1e-1)) +
  scale_colour_manual(values = C_APP, labels = c(SS1 = "affine subset", SS2 = "quadratic subset", FF = "Q4, node on peak", FFh = "Q4, mid-element"), name = NULL) +
  scale_shape_manual(values = S_APP, labels = c(SS1 = "affine subset", SS2 = "quadratic subset", FF = "Q4, node on peak", FFh = "Q4, mid-element"), name = NULL) +
  scale_linetype_manual(values = c("solid", "42", "11"), labels = c("Star2", "Star5", "synthetic"), name = NULL) +
  labs(x = "subset / element size (px)", y = "noise floor (px)") +
  guides(colour = guide_legend(ncol = 1), shape = guide_legend(ncol = 1), linetype = guide_legend(ncol = 1, keywidth = unit(7, "mm")))
mei <- ms[is.finite(MEI), .(MEI = mean(sort(MEI)[1:3])), by = .(set, approach)]
p02c <- ggplot(mei, aes(MEI, approach, colour = approach, shape = set)) +
  geom_point(size = 1.6, position = position_dodge(width = 0.55)) +
  scale_colour_manual(values = C_APP, guide = "none") + scale_shape_manual(values = c(16, 1, 4), labels = c("Star2", "Star5", "synthetic"), name = NULL) +
  scale_y_discrete(labels = c(SS1 = "affine subset", SS2 = "quadratic subset", FF = "Q4, node on peak", FFh = "Q4, mid-element"), limits = rev(names(C_APP))) + scale_x_continuous(limits = c(0.2, 0.62)) +
  labs(x = "MEI (px²)", y = NULL) + guides(shape = guide_legend(ncol = 1))
L_APP2 <- c(SS1 = "affine subset", SS2 = "quadratic subset", FF = "Q4, node on peak", FFh = "Q4, mid-element")
fig02 <- p02a / (p02b | p02c) + plot_layout(heights = c(1, 1.15)) + plot_annotation(tag_levels = "a", tag_prefix = "(", tag_suffix = ")")
save_fig(fig02, "Fig02_star_verification", h = 13)

# =====================================================================================================================
# Figure 4 - error budget of block 2 (share of the total sum of squares, log10 median |error|)
# =====================================================================================================================
an <- rd("04_b2_anova_screen_l_med_abs.csv")
an[, kind := fifelse(term == "Residuals", "residual", fifelse(stratum == "Within", "sub-plot: algorithm setting", "whole plot: image pair"))]
res_share <- an[term == "Residuals", sum(share)]
top <- an[term != "Residuals"][order(-share)][1:14]
rest <- an[term != "Residuals", sum(share)] - top[, sum(share)]
nice <- function(t) { t <- gsub(":", " × ", t); t <- sub("^interp", "interpolation", t); gsub("interp\\b", "interpolation", t) }
bud <- rbind(top[, .(label = nice(term), share, kind)],
             data.table(label = sprintf("other %d terms", an[term != "Residuals", .N] - 14), share = rest, kind = "other"),
             data.table(label = "residual (all strata)", share = res_share, kind = "residual"))
bud[, label := factor(label, rev(label))]
fig04 <- ggplot(bud, aes(share, label, fill = kind)) +
  geom_col(width = 0.72, colour = "#555555", linewidth = 0.25) +
  geom_text(aes(label = sprintf("%.1f", 100 * share)), hjust = -0.2, size = 2.85, colour = INK) +
  scale_fill_manual(values = c("whole plot: image pair" = "#1757ac", "sub-plot: algorithm setting" = "#f9b48f",
                               other = "#e3e3e3", residual = "#8c8c8c"), name = NULL,
                    breaks = c("whole plot: image pair", "sub-plot: algorithm setting", "other", "residual")) +
  scale_x_continuous(labels = function(x) 100 * x, expand = expansion(mult = c(0, 0.08))) +
  labs(x = "share of the total sum of squares (%)", y = NULL) +
  theme(panel.grid.major.y = element_blank()) + guides(fill = guide_legend(nrow = 2))
save_fig(fig04, "Fig04_error_budget", w = 15, h = 9)

# =====================================================================================================================
# Figure 5 - main-effect and two-factor interaction matrix (NIST style), block 2
# =====================================================================================================================
D <- readRDS(file.path(DAT, "phaseC.rds")); b2 <- as.data.table(D$b2)
FAC <- c(texture = "texture", noise = "noise", interp = "interpolation", approach = "approach", size = "size")
LEVLAB <- list(texture = c(speckle = "S", DSC_0012 = "C1", DSC_0083 = "C2", beam_nat = "C3", beam_led = "C4"), noise = c("0" = "σ 0", "2" = "σ 2"),
               interp = c(BL = "BL", B3 = "B3", B5 = "B5"), approach = c(SS1 = "SS1", SS2 = "SS2", FF = "Q4"),
               size = c("17" = "17", "33" = "33", "65" = "65"))
for (f in names(FAC)) b2[, (f) := factor(as.character(get(f)), names(LEVLAB[[f]]))]
yr <- range(10^b2[, mean(l_med_abs), by = c("texture", "noise", "interp")]$V1) * c(0.8, 1.25)
yr <- c(min(yr[1], 10^min(b2[, mean(l_med_abs), by = .(texture, noise)]$V1) * 0.8), yr[2])
ylim5 <- c(0.003, 0.08)
# spread end-of-line labels so that they keep a minimum distance on the log10 axis
spread <- function(y, gap = 0.11) {
  o <- order(y); z <- log10(y[o])
  for (i in seq_along(z)[-1]) z[i] <- max(z[i], z[i - 1] + gap)
  z <- z - (mean(z) - mean(log10(y[o])))                       # re-centre on the data
  out <- numeric(length(y)); out[o] <- 10^z; out
}
LAST <- names(FAC)[length(FAC)]
cell <- function(fr, fc) {
  labelled <- fc == LAST && fr != fc            # line labels only in the last column of each row
  base <- theme(axis.title = element_blank(), plot.margin = margin(2, if (labelled) 2 else 2, 2, 2), legend.position = "none",
                axis.text.y = if (fr == fc) element_text() else element_blank(),
                axis.text.x = element_text(size = if (fc == "texture") 6.5 else 8))
  if (fr == fc) {
    m <- b2[, .(y = 10^mean(l_med_abs)), by = fc]
    p <- ggplot(m, aes(get(fc), y, group = 1)) + geom_line(colour = INK, linewidth = 0.5) + geom_point(colour = INK, size = 1.2) +
      annotate("text", x = 0.55, y = ylim5[2], label = FAC[[fc]], hjust = 0, vjust = 1, size = 3.0, fontface = "bold", colour = INK)
  } else {
    m <- b2[, .(y = 10^mean(l_med_abs)), by = c(fr, fc)]
    k <- nlevels(m[[fr]]); cols <- switch(as.character(k), "2" = c("#84b9f3", "#0e3d7e"), "3" = c("#84b9f3", "#2370cd", "#0e3d7e"), "4" = c("#a9cdf6", "#5b9be6", "#1f5fb5", "#0a2a58"), c("#b7d6f8", "#7fb0ee", "#3f82d8", "#1a55a6", "#0a2a58"))
    p <- ggplot(m, aes(get(fc), y, colour = get(fr), group = get(fr), shape = get(fr))) + geom_line(linewidth = 0.45) + geom_point(size = 1.1) +
      scale_colour_manual(values = setNames(cols, levels(m[[fr]]))) + scale_shape_manual(values = setNames(c(16, 17, 15, 18, 4)[seq_len(k)], levels(m[[fr]])))
    if (labelled) {
      last <- m[get(fc) == levels(get(fc))[nlevels(get(fc))]]
      last[, `:=`(x0 = nlevels(m[[fc]]), yl = spread(y, 0.17), lab = LEVLAB[[fr]][as.character(get(fr))])]
      p <- p + geom_segment(data = last, aes(x = x0 + 0.06, xend = x0 + 0.3, y = y, yend = yl), linewidth = 0.25, show.legend = FALSE) +
        geom_text(data = last, aes(x = x0 + 0.36, y = yl, label = lab), hjust = 0, size = 2.85, colour = INK2, show.legend = FALSE)
    }
  }
  p + scale_y_log10(limits = ylim5, breaks = c(0.005, 0.01, 0.02, 0.05)) +
    scale_x_discrete(labels = LEVLAB[[fc]], expand = expansion(add = if (labelled) c(0.35, 1.35) else c(0.45, 0.45))) +
    coord_cartesian(clip = "off") + base
}
plots <- list()
for (fr in names(FAC)) for (fc in names(FAC)) {
  plots[[length(plots) + 1]] <- if (match(fr, names(FAC)) > match(fc, names(FAC))) plot_spacer() else cell(fr, fc)
}
fig05 <- wrap_plots(plots, ncol = 5)
save_fig(fig05, "Fig05_interaction_matrix", w = 15, h = 15)

# =====================================================================================================================
# Figure S2 (supplement) - block 1: sub-pixel bias vs imposed shift
# =====================================================================================================================
bc <- rd("03_b1_bias_curves.csv")[approach == "SS2" & size == 33]
bc[, `:=`(interp = factor(interp, names(C_INT)), texture = factor(texture, names(L_TEX)),
          noise = factor(noise, c(0, 2), c("noise-free", "noise σ = 2 grey levels")))]
figS2 <- ggplot(bc, aes(shift_px, bias, colour = interp, fill = interp)) +
  geom_hline(yintercept = 0, colour = "#bdbdbd", linewidth = 0.3) +
  geom_ribbon(aes(ymin = lo, ymax = hi), alpha = 0.18, colour = NA) +
  geom_line(linewidth = 0.55) + geom_point(aes(shape = interp), size = 1.4) +
  facet_grid(noise ~ texture, labeller = labeller(texture = L_TEX), scales = "free_y") +
  scale_colour_manual(values = C_INT, labels = L_INT, name = NULL) + scale_fill_manual(values = C_INT, labels = L_INT, name = NULL) +
  scale_shape_manual(values = c(BL = 1, B3 = 16, B5 = 17, B7 = 15), labels = L_INT, name = NULL) +
  scale_x_continuous(breaks = seq(0, 0.5, 0.1)) +
  labs(x = "imposed sub-pixel shift (px)", y = "mean displacement error (px)")
save_fig(figS2, "FigS2_subpixel_bias", h = 9.5)

# =====================================================================================================================
# Figure 6 - effect sizes as ratios with 95 % CI (interpolation, approach) and equivalence (optimizer, criterion)
# =====================================================================================================================
ci <- rd("04_b2_contrast_interp_by_approach_noise.csv")
ci[, `:=`(contrast = factor(contrast, c("B3 - BL", "B5 - B3"), c("B3 / BL", "B5 / B3")),
          approach = factor(approach, c("SS1", "SS2", "FF")), noise = factor(noise, c(0, 2), c("σ 0", "σ 2")))]
band <- annotate("rect", xmin = 1 / 1.1, xmax = 1.1, ymin = -Inf, ymax = Inf, fill = "#efefef")
p06a <- ggplot(ci, aes(ratio, approach, colour = approach, shape = noise)) + band +
  geom_vline(xintercept = 1, colour = "#9a9a9a", linewidth = 0.3) +
  geom_pointrange(aes(xmin = ratio_lo, xmax = ratio_hi), size = 0.25, position = position_dodge(width = 0.6)) +
  facet_wrap(~contrast, ncol = 1) + scale_x_log10(breaks = c(0.3, 0.4, 0.5, 0.7, 1), expand = expansion(mult = 0.08)) +
  scale_y_discrete(labels = c(SS1 = "SS1", SS2 = "SS2", FF = "Q4"), limits = rev) + scale_colour_manual(values = C_APP, guide = "none") +
  scale_shape_manual(values = c(16, 1), name = NULL) + labs(x = "error ratio", y = "approach")
ca <- rd("04_b2_contrast_approach_by_size_texture_noise.csv")[noise == 2 & contrast != "SS1 - SS2"]
ca[, `:=`(contrast = factor(contrast, c("SS1 - FF", "SS2 - FF"), c("SS1 / Q4", "SS2 / Q4")),
          texture = factor(texture, names(L_TEX)), size = factor(size))]
p06b <- ggplot(ca, aes(ratio, size, colour = texture, shape = texture)) + band +
  geom_vline(xintercept = 1, colour = "#9a9a9a", linewidth = 0.3) +
  geom_pointrange(aes(xmin = ratio_lo, xmax = ratio_hi), size = 0.25, position = position_dodge(width = 0.6)) +
  facet_wrap(~contrast, ncol = 1) + scale_x_log10(breaks = c(0.25, 0.5, 1, 2)) + scale_y_discrete(limits = rev) +
  scale_colour_manual(values = c(speckle = "#6a4ce2", DSC_0012 = "#008a17", DSC_0083 = "#ee7fac", beam_nat = "#f2a600", beam_led = "#00b894"), labels = L_TEX, name = NULL) +
  scale_shape_manual(values = c(16, 17, 15, 18, 4), labels = L_TEX, name = NULL) +
  labs(x = "error ratio, σ 2", y = "size (px)") + guides(colour = guide_legend(nrow = 3))
eo <- rd("04_b2_equivalence_optimizer_by_interp_approach.csv")[, what := "GN / LM"]
ec <- rd("04_b2_equivalence_criterion_by_interp_approach.csv")[, what := "ZNSSD / SSD"]
eq <- rbind(eo, ec, fill = TRUE)
eq[, `:=`(approach = factor(approach, c("SS1", "SS2", "FF")), interp = factor(interp, c("BL", "B3", "B5")),
          equivalent = factor(equivalent, c(TRUE, FALSE), c("equivalent", "not equivalent")))]
eq[, fillkey := fifelse(equivalent == "equivalent", as.character(approach), "open")]
p06c <- ggplot(eq, aes(ratio, interp, colour = approach, shape = approach, fill = fillkey)) + band +
  geom_vline(xintercept = 1, colour = "#9a9a9a", linewidth = 0.3) +
  geom_pointrange(aes(xmin = ratio_lo90, xmax = ratio_hi90), size = 0.25, position = position_dodge(width = 0.6)) +
  facet_wrap(~what, ncol = 1) + scale_x_log10(breaks = c(0.5, 0.7, 1, 1.4)) + scale_y_discrete(limits = rev) +
  scale_colour_manual(values = C_APP, labels = c(SS1 = "SS1", SS2 = "SS2", FF = "Q4"), name = NULL) + scale_shape_manual(values = c(SS1 = 21, SS2 = 24, FF = 22), labels = c(SS1 = "SS1", SS2 = "SS2", FF = "Q4"), name = NULL) +
  scale_fill_manual(values = c(C_APP, open = "white"), guide = "none") +
  geom_text(data = data.table(what = "GN / LM", x = 0.42, y = 2), aes(x, y, label = "open symbols:\nnot equivalent"),
            inherit.aes = FALSE, hjust = 0, size = 2.85, colour = INK2) +
  labs(x = "error ratio, 90 % CI", y = "interpolation") +
  guides(colour = guide_legend(nrow = 3), shape = guide_legend(nrow = 3))
fig06 <- (p06a | p06b | p06c) + plot_annotation(tag_levels = "a", tag_prefix = "(", tag_suffix = ")")
save_fig(fig06, "Fig06_effect_ratios", h = 10.5)

# =====================================================================================================================
# Figure 7 - inverse crime: image generator as experimental factor
# =====================================================================================================================
ba <- rd("09_b1_bias_amplitude_by_generator.csv")[approach == "SS2" & size == 33]
ba <- melt(ba, measure.vars = list(c("a1_mean_plugin", "a1_mean_camera"), c("a1_se_plugin", "a1_se_camera")),
           variable.name = "generator", value.name = c("a1", "se"))
ba[, `:=`(generator = factor(c("plugin", "camera")[generator], c("plugin", "camera")), interp = factor(interp, names(C_INT)),
          texture = factor(texture, names(L_TEX)), noise = factor(noise, c(0, 2), c("noise-free", "σ 2")))]
ba[, amp := pmax(abs(a1), 2e-5)]
p07a <- ggplot(ba[noise == "noise-free"], aes(interp, amp, colour = generator, shape = generator, group = generator)) +
  geom_line(linewidth = 0.4) + geom_point(size = 1.4) +
  geom_errorbar(aes(ymin = pmax(abs(a1) - 1.96 * se, 2e-5), ymax = abs(a1) + 1.96 * se), width = 0.15, linewidth = 0.3) +
  facet_wrap(~texture, labeller = as_labeller(LEVLAB$texture)) +
  scale_y_log10(breaks = c(1e-4, 1e-3, 1e-2), labels = c("0.0001", "0.001", "0.01")) + scale_x_discrete(labels = c("BL", "3", "5", "7")) +
  scale_colour_manual(values = C_GEN, labels = L_GEN, guide = "none") + scale_shape_manual(values = c(plugin = 17, camera = 16), labels = L_GEN, guide = "none") +
  labs(x = "interpolation (BL or B-spline order)", y = "bias amplitude |a1| (px)")
ig <- rd("09_b2_interp_contrasts_by_generator.csv")
ig[, `:=`(generator = factor(generator, c("plugin", "camera")), noise = factor(noise, c(0, 2), c("noise-free", "noise σ 2")),
          contrast = factor(contrast, c("B3 - BL", "B5 - B3"), c("B3 / BL", "B5 / B3")))]
p07b <- ggplot(ig, aes(ratio, contrast, colour = generator, shape = generator)) + band +
  geom_vline(xintercept = 1, colour = "#9a9a9a", linewidth = 0.3) +
  geom_pointrange(aes(xmin = ratio_lo, xmax = ratio_hi), size = 0.3, position = position_dodge(width = 0.5)) +
  geom_text(aes(label = sprintf("%.2f", ratio), vjust = ifelse(generator == "camera", -0.9, 1.9)),
            position = position_dodge(width = 0.5), size = 2.85, colour = INK2, show.legend = FALSE) +
  facet_wrap(~noise, ncol = 1) + scale_x_log10(breaks = c(0.2, 0.3, 0.5, 0.7, 1), expand = expansion(mult = 0.1)) + scale_y_discrete(limits = rev) +
  scale_colour_manual(values = C_GEN, labels = L_GEN, name = NULL) + scale_shape_manual(values = c(plugin = 17, camera = 16), labels = L_GEN, name = NULL) +
  labs(x = "error ratio, 95 % CI", y = NULL)
fig07 <- (p07a + p07b + plot_layout(widths = c(1.45, 1), guides = "collect")) + plot_annotation(tag_levels = "a", tag_prefix = "(", tag_suffix = ")") &
  theme(legend.position = "bottom")
save_fig(fig07, "Fig07_generator_inverse_crime", h = 8.5)

# =====================================================================================================================
# Figures 8 and 9 - error distribution shape: L-moment diagram and coverage factors relative to Gaussian
# =====================================================================================================================
dist <- rd("distribution_block2.csv", DAT)
dist[, `:=`(tau3 = (tau3_x + tau3_y) / 2, tau4 = (tau4_x + tau4_y) / 2, k95 = (k95_x + k95_y) / 2, k99 = (k99_x + k99_y) / 2,
            n_pts = round((n_x + n_y) / 2))]
b2d <- merge(as.data.table(D$b2)[, .(run_id, texture, noise, load, level, approach, interp, size)], dist, by = "run_id")
ref <- rd("10_gaussian_reference_by_n_b2.csv")
b2d <- merge(b2d, ref, by.x = "n_pts", by.y = "n")
b2d[, `:=`(k95_rel = k95 / k95_ref, k99_rel = k99 / k99_ref, texture = factor(texture, names(L_TEX)),
           approach = factor(approach, c("SS1", "SS2", "FF")), noise = factor(noise, c(0, 2), c("noise-free", "noise σ 2")))]
lm_ref <- data.table(name = c("Gaussian", "logistic", "Laplace", "uniform"), tau3 = 0, tau4 = c(0.1226, 0.1667, 0.2357, 0))
cellm <- b2d[, .(tau3 = median(tau3, na.rm = TRUE), tau4 = median(tau4, na.rm = TRUE)), by = .(texture, noise, load, level, approach, interp, size)]
fig08 <- ggplot(cellm, aes(tau3, tau4, colour = approach, shape = approach)) +
  geom_hline(yintercept = 0.1226, colour = "#cfcfcf", linewidth = 0.3) + geom_vline(xintercept = 0, colour = "#cfcfcf", linewidth = 0.3) +
  geom_point(size = 0.9, alpha = 0.7) +
  geom_point(data = lm_ref, aes(tau3, tau4), inherit.aes = FALSE, shape = 4, size = 2, stroke = 0.6, colour = INK) +
  geom_label(data = lm_ref[, .(name, tau4, texture = factor("speckle", names(L_TEX)))], aes(-0.04, tau4, label = name), inherit.aes = FALSE, size = 2.85, hjust = 1, colour = INK,
             label.size = 0, label.padding = unit(0.5, "mm"), fill = alpha("white", 0.85)) +
  facet_grid(noise ~ texture, labeller = labeller(texture = L_TEX)) +
  scale_colour_manual(values = C_APP, labels = L_APP, name = NULL) + scale_shape_manual(values = S_APP, labels = L_APP, name = NULL) +
  coord_cartesian(xlim = c(-0.36, 0.62), ylim = c(-0.1, 0.6)) + scale_x_continuous(breaks = c(-0.2, 0, 0.2, 0.4, 0.6)) +
  labs(x = expression("L-skewness " * tau[3]), y = expression("L-kurtosis " * tau[4]))
save_fig(fig08, "Fig08_lmoment_diagram", h = 10)

kk <- melt(b2d, id.vars = c("texture", "noise", "size"), measure.vars = c("k95_rel", "k99_rel"), variable.name = "level_cov", value.name = "krel")
kk[, `:=`(level_cov = factor(level_cov, c("k95_rel", "k99_rel"), c("95 % coverage", "99 % coverage")), size = factor(size))]
fig09 <- ggplot(kk, aes(size, krel, fill = noise)) +
  annotate("rect", xmin = -Inf, xmax = Inf, ymin = 0.95, ymax = 1.05, fill = "#efefef") +
  geom_hline(yintercept = 1, colour = "#9a9a9a", linewidth = 0.3) +
  geom_boxplot(outlier.size = 0.15, outlier.alpha = 0.4, linewidth = 0.25, width = 0.7, position = position_dodge(width = 0.8)) +
  facet_grid(level_cov ~ texture, labeller = labeller(texture = L_TEX)) +
  scale_fill_manual(values = c("noise-free" = "#84b9f3", "noise σ 2" = "#1b64be"), name = NULL) +
  coord_cartesian(ylim = c(0.6, 1.8)) +
  labs(x = "subset / element size (px)", y = "coverage factor / Gaussian value for the same n")
save_fig(fig09, "Fig09_coverage_factors", h = 10)

# =====================================================================================================================
# Figure S3 (supplement) - accuracy vs computing time per configuration
# =====================================================================================================================
pa <- rd("06_b2_pareto_all_conditions.csv")
pc <- pa[, .(err = median(err), time = median(time), front = mean(on_front)), by = .(config, approach, interp, size)]
pc[, `:=`(approach = factor(approach, c("SS1", "SS2", "FF")), interp = factor(interp, c("BL", "B3", "B5")))]
figS3 <- ggplot(pc, aes(time, err, colour = approach, shape = approach)) +
  geom_point(aes(size = front), alpha = 0.8) +
  scale_x_log10() + scale_y_log10(breaks = log_breaks(1e-3, 1e-1)) + scale_size(range = c(0.5, 3.2), name = "share of conditions on the Pareto front", labels = pct) +
  scale_colour_manual(values = C_APP, labels = L_APP, name = NULL) + scale_shape_manual(values = S_APP, labels = L_APP, name = NULL) +
  labs(x = "computing time per field (s)", y = "median |error| (px), median over conditions") +
  theme(legend.box = "vertical") + guides(colour = guide_legend(order = 1), shape = guide_legend(order = 1))
save_fig(figS3, "FigS3_cost_accuracy", w = 15, h = 10)
cat("done\n")
