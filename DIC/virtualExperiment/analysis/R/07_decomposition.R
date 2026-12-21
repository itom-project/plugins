# =====================================================================================================================
# 07_decomposition.R - systematic / random error decomposition and model-error check (plan 6.7)
#
# Input: pointwise_decomp_block*.csv from py/phaseC_pointwise.py. Per condition x configuration:
#   sys_rms  = RMS over the ROI of the mean error over the 5 replicates (texture-independent systematic error:
#              shape-function mismatch, Q4 discretisation; realisation-specific interpolation bias averages out partly)
#   rand_rms = RMS of the scatter around it (noise + texture realisation)
# Expected scaling: model error ~ size^2 for curved fields (PB, DC) with affine subsets / Q4 elements (slope +2 on
# log-log axes), random error ~ 1/size (slope -1).
# Error maps: py/phaseC_maps.py (sysmaps_block*.npz).
# =====================================================================================================================
source("00_setup.R")
D <- readRDS(file.path(DIR_DAT, "phaseC.rds"))
pw <- D$pw2
if (is.null(pw)) stop("pointwise_decomp_block2.csv missing - run py/phaseC_pointwise.py and 01_prepare.R first")

# ---- 1. tables -------------------------------------------------------------------------------------------------------
save_tab(pw[, .(sys_rms = gmean(sys_rms), rand_rms = gmean(rand_rms), tot_rms = gmean(tot_rms)),
            by = .(approach, size, load, level, noise)][order(approach, load, level, noise, size)], "07_b2_decomp_by_approach_size_load_level_noise")
save_tab(pw[, .(sys_rms = gmean(sys_rms), rand_rms = gmean(rand_rms)), by = .(approach, interp, noise, texture)],
         "07_b2_decomp_by_approach_interp_noise_texture")

# ---- 2. systematic vs random error versus size (reference configuration: B5, LM, ZNSSD) -----------------------------
ref <- pw[interp == "B5" & optimizer == "LM" & criterion == "ZNSSD"]
long <- melt(ref, id.vars = c("texture", "load", "level", "noise", "approach", "size", "size_px"),
             measure.vars = c("sys_rms", "rand_rms"), variable.name = "part", value.name = "rms")
p <- ggplot(long[texture == "speckle"], aes(size_px, rms, colour = approach, linetype = part, group = interaction(approach, part))) +
  geom_line(linewidth = 0.6) + geom_point(size = 1.3) +
  facet_grid(noise + level ~ load, labeller = label_both) + scale_x_log10(breaks = c(17, 33, 65)) + scale_y_log10() +
  scale_colour_fixed(labels = LAB$approach) +
  labs(x = "subset / cell size (px)", y = "RMS error (px)", colour = NULL, linetype = NULL,
       title = "Block 2 - systematic (model) and random error, speckle, B5 / LM / ZNSSD")
save_fig(p, "07_b2_sys_rand_vs_size", w = 18, h = 18)

# ---- 3. scaling exponents: log10(rms) ~ log10(size) per approach x load x level x noise x texture -------------------
slopes <- long[, {
  f <- lm(log10(rms) ~ log10(size_px))
  .(slope = coef(f)[2], r2 = summary(f)$r.squared)
}, by = .(part, approach, load, level, noise, texture)]
save_tab(dcast(slopes, approach + load + level + noise + texture ~ part, value.var = "slope")[order(approach, load, level, noise, texture)],
         "07_b2_scaling_exponents")
p <- ggplot(slopes, aes(interaction(level, load, sep = " "), slope, colour = approach)) +
  geom_hline(yintercept = c(-1, 0, 2), colour = "#999999", linetype = "dotted") +
  geom_point(position = position_dodge(0.5), size = 1.6) + facet_grid(part ~ noise + texture, labeller = label_both) +
  scale_colour_fixed(labels = LAB$approach) +
  labs(x = "level / load", y = "exponent of size", colour = NULL,
       title = "Scaling of the error with size (expected: model error +2, random error -1)") +
  theme(axis.text.x = element_text(angle = 45, hjust = 1))
save_fig(p, "07_b2_scaling_exponents", w = 22, h = 12)

# ---- 4. block 1: systematic part of the rigid-shift error ------------------------------------------------------------
if (!is.null(D$pw1)) {
  save_tab(D$pw1[, .(sys_rms = gmean(sys_rms), rand_rms = gmean(rand_rms), sys_mean_x = mean(sys_mean_x)),
                 by = .(texture, noise, shift, approach, interp, size)], "07_b1_decomp")
}
log_msg("07_decomposition done")
