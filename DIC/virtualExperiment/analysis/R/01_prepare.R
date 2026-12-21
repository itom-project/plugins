# =====================================================================================================================
# 01_prepare.R - read the Phase C results, code the factors, derive responses (plan 6.1)
#
# Input : results/block1.csv, results/block2.csv (phaseC_driver.py)
#         analysis/output/data/texture_metrics.csv          (py/phaseC_texture_metrics.py, optional)
#         analysis/output/data/pointwise_decomp_block*.csv  (py/phaseC_pointwise.py, optional)
# Output: analysis/output/data/phaseC.rds  (list b1, b2, tex, pw1, pw2)
# Working directory: analysis/R (open PhaseC.Rproj in RStudio)
# =====================================================================================================================
source("00_setup.R")

code_factors <- function(d) {
  for (f in intersect(names(LEV), names(d))) {
    lev <- LEV[[f]][LEV[[f]] %in% unique(as.character(d[[f]]))]
    d[, (f) := factor(as.character(get(f)), levels = lev)]
  }
  d
}

read_block <- function(k) {
  d <- fread(file.path(RES, sprintf("block%d.csv", k)), colClasses = list(character = c("noise", "size", "level", "shift", "rep", "error")))
  stopifnot(!anyDuplicated(d$run_id))
  d[is.na(error), error := ""]
  if (any(d$error != "")) warning(sprintf("block %d: %d runs with errors - excluded", k, sum(d$error != "")))
  d <- d[error == "" | is.na(error)]
  d[, error := NULL]
  if (k == 1) d[, c("load", "level") := NULL] else d[, shift := NULL]
  # numeric copies for trend analyses
  d[, size_px := as.numeric(size)]
  d[, noise_sd := as.numeric(noise)]
  if (k == 1) {
    d[, shift := as.character(as.numeric(shift))]          # "0", "0.1", ...
    d[, shift_px := as.numeric(shift)]
  } else {
    d[, level := as.character(as.numeric(level))]          # "0.005", "0.02"
    d[, level_num := as.numeric(level)]
  }
  d <- code_factors(d)
  # experimental units (plan 2.1)
  d[, realisation := factor(paste(texture, rep, sep = "_r"))]
  d[, pair_id := factor(pair_id)]
  d[, condition := factor(do.call(paste, c(.SD, sep = "|"))), .SDcols = WP_FACTORS[[paste0("b", k)]]]
  d[, config := factor(do.call(paste, c(.SD, sep = "_"))), .SDcols = intersect(c("approach", "interp", "optimizer", "criterion", "size"), names(d))]
  d[, stratum := factor(paste(texture, "sigma", noise))]
  # derived responses
  d[, abs_bias_x := abs(bias_x)]
  d[, bias_abs := sqrt(bias_x^2 + bias_y^2)]
  d[, sd_xy := sqrt((sd_x^2 + sd_y^2) / 2)]
  d[, converged := as.integer(conv_frac >= 1)]
  d[, gross := as.integer(frac_gt_0p1 > 0)]
  d[, n_gross := round(frac_gt_0p1 * n_pts)]
  # exact zeros (block 1: s = 0, sigma = 0 -> identical images) are excluded from the log models only
  d[, excl_log := med_abs <= 0]
  for (r in c("med_abs", "rmse", "p95_abs", "max_abs", "sd_x", "sd_y", "sd_xy", "time_s", "iter_mean")) {
    d[, (paste0("l_", r)) := ifelse(get(r) > 0, log10(get(r)), NA_real_)]
  }
  d[]
}

b1 <- read_block(1)
b2 <- read_block(2)
log_msg("block 1: %d runs (%d pairs), block 2: %d runs (%d pairs)", nrow(b1), uniqueN(b1$pair_id), nrow(b2), uniqueN(b2$pair_id))
log_msg("block 1: %d runs with exact zero error (excluded from log models)", sum(b1$excl_log))

# balance check: every configuration on every image pair
chk <- function(d) d[, .N, by = pair_id][, unique(N)]
stopifnot(length(chk(b1)) == 1, length(chk(b2)) == 1)

# ---- texture metrics (covariates, plan 6.1) -------------------------------------------------------------------------
tex <- NULL
f_tex <- file.path(DIR_DAT, "texture_metrics.csv")
if (file.exists(f_tex)) {
  tex <- fread(f_tex, colClasses = list(character = c("rep", "size")))
  tex <- code_factors(tex)
  tex[, realisation := factor(paste(texture, rep, sep = "_r"))]
  keys <- c("texture", "rep", "size")
  b1 <- merge(b1, tex[block == 1, c(keys, "mig", "grey_sd", "sssig_x", "sssig_y", "pred_sd_x", "pred_sd_y"), with = FALSE],
              by = keys, all.x = TRUE, sort = FALSE)
  b2 <- merge(b2, tex[block == 2, c(keys, "mig", "grey_sd", "sssig_x", "sssig_y", "pred_sd_x", "pred_sd_y"), with = FALSE],
              by = keys, all.x = TRUE, sort = FALSE)
  # predicted random error scales with the noise sigma (metrics were computed for sigma = 2)
  scale_pred <- function(d) {
    d[, `:=`(pred_sd_x = pred_sd_x * noise_sd / 2, pred_sd_y = pred_sd_y * noise_sd / 2)]
    d[, snr := ifelse(noise_sd > 0, mig / noise_sd, Inf)]
  }
  scale_pred(b1)
  scale_pred(b2)
} else {
  log_msg("texture_metrics.csv not found - run py/phaseC_texture_metrics.py for the covariates")
}

# ---- pointwise decomposition (plan 6.7) -----------------------------------------------------------------------------
read_pw <- function(k) {
  f <- file.path(DIR_DAT, sprintf("pointwise_decomp_block%d.csv", k))
  if (!file.exists(f)) { log_msg("%s not found - run py/phaseC_pointwise.py", basename(f)); return(NULL) }
  d <- fread(f, colClasses = list(character = c("noise", "size", intersect(c("level", "shift"), names(fread(f, nrows = 1))))))
  if ("shift" %in% names(d)) d[, shift := as.character(as.numeric(shift))]
  if ("level" %in% names(d)) d[, level := as.character(as.numeric(level))]
  d[, size_px := as.numeric(size)]
  code_factors(d)
}
pw1 <- read_pw(1)
pw2 <- read_pw(2)

saveRDS(list(b1 = b1, b2 = b2, tex = tex, pw1 = pw1, pw2 = pw2), file.path(DIR_DAT, "phaseC.rds"))
log_msg("saved %s", file.path(DIR_DAT, "phaseC.rds"))

# ---- overview table ---------------------------------------------------------------------------------------------------
ov <- rbind(
  b1[, .(block = 1, runs = .N, pairs = uniqueN(pair_id), realisations = uniqueN(realisation), configs = uniqueN(config),
         zero_runs = sum(excl_log), med_med_abs = median(med_abs), max_med_abs = max(med_abs),
         share_converged = mean(converged), share_gross = mean(gross), dic_time_h = sum(time_s) / 3600)],
  b2[, .(block = 2, runs = .N, pairs = uniqueN(pair_id), realisations = uniqueN(realisation), configs = uniqueN(config),
         zero_runs = sum(excl_log), med_med_abs = median(med_abs), max_med_abs = max(med_abs),
         share_converged = mean(converged), share_gross = mean(gross), dic_time_h = sum(time_s) / 3600)])
save_tab(ov, "01_overview")
print(ov)
