# =====================================================================================================================
# Phase C - DIC virtual experiment: common setup (packages, paths, helper functions)
#
# All analysis scripts source this file. Set the project directory once:
#   - default F:/DIC/phaseC_2026, or
#   - environment variable PHASEC_DIR (e.g. Sys.setenv(PHASEC_DIR = "F:/DIC/phaseC_2026") before sourcing)
# Outputs go to <PHASEC_DIR>/analysis/output/{tables,figures,data}.
# Analysis plan: <PHASEC_DIR>/DIC_PhaseC_DOE_and_Analysis_Plan.pdf (section numbers referenced as "plan 6.x").
# =====================================================================================================================

# ---- packages --------------------------------------------------------------------------------------------------------
# These are R packages (installed inside R, not with pip). Required: data.table ggplot2 patchwork lme4 lmerTest emmeans;
# used by single scripts: glmmTMB brglm2 ARTool. On Windows the binaries come from the Posit Package Manager, which
# offers Windows binaries for the current R release (no Rtools / compiler needed); CRAN is the fallback.
pkgs <- c("data.table", "ggplot2", "patchwork", "lme4", "lmerTest", "emmeans", "glmmTMB", "brglm2", "ARTool")
if (.Platform$OS.type == "windows") {
  options(repos = c(PPM = "https://packagemanager.posit.co/cran/latest", CRAN = "https://cloud.r-project.org"),
          pkgType = "binary", install.packages.compile.from.source = "never")
} else {
  options(repos = c(CRAN = "https://cloud.r-project.org"))
}
have <- function(p) vapply(p, requireNamespace, logical(1), quietly = TRUE)
missing <- pkgs[!have(pkgs)]
if (length(missing) && !nzchar(Sys.getenv("PHASEC_NO_INSTALL"))) {
  message("installing missing R packages: ", paste(missing, collapse = ", "))
  try(install.packages(missing, dependencies = c("Depends", "Imports", "LinkingTo")))
  missing <- pkgs[!have(pkgs)]
}
required <- c("data.table", "ggplot2", "patchwork", "lme4", "lmerTest", "emmeans")
if (any(required %in% missing))
  stop("required R packages missing: ", paste(intersect(required, missing), collapse = ", "),
       "\nSee README.md, section 'Installing the R packages'. R version: ", R.version.string)
if (length(missing)) message("optional packages not available (some steps will be skipped): ", paste(missing, collapse = ", "))
suppressPackageStartupMessages({
  library(data.table)
  library(ggplot2)
  library(patchwork)
  library(lme4)
  library(lmerTest)
  library(emmeans)
})

# ---- paths -----------------------------------------------------------------------------------------------------------
BASE <- Sys.getenv("PHASEC_DIR", "F:/DIC/phaseC_2026")
# which Phase C run: "cam" = camera-model images (DIC Challenge aligned, results_cam -> analysis/output_cam),
#                    "plugin" = first run with DICGenImages images (results -> analysis/output)
RUN  <- Sys.getenv("PHASEC_RUN", "cam")
# which data set: PHASEC_SUFFIX = "_all" (default, paper: all runs merged by ../../phaseC_merge_runs.py, five textures
#                  S, C1-C4), "_v2" (independent concrete regions only), "" (first version, three textures)
SUFFIX <- Sys.getenv("PHASEC_SUFFIX", "_all")
RES  <- file.path(BASE, paste0(if (RUN == "plugin") "results" else "results_cam", SUFFIX))
OUT  <- file.path(BASE, "analysis", paste0(if (RUN == "plugin") "output" else "output_cam", SUFFIX))
message("Phase C run: ", RUN, "  (results: ", RES, ", output: ", OUT, ")")
DIR_TAB <- file.path(OUT, "tables")
DIR_FIG <- file.path(OUT, "figures")
DIR_DAT <- file.path(OUT, "data")
for (d in c(DIR_TAB, DIR_FIG, DIR_DAT)) dir.create(d, recursive = TRUE, showWarnings = FALSE)

# ---- options ---------------------------------------------------------------------------------------------------------
# sum-to-zero contrasts: main effects are averaged over the other factors (balanced design -> type I = type III)
options(contrasts = c("contr.sum", "contr.poly"), datatable.print.nrows = 50, width = 160)
# emmeans: Satterthwaite df for lmer models with ~20,000 observations (Kenward-Roger is infeasible at this size and
# coincides with Satterthwaite for balanced split-plot designs)
emm_options(lmer.df = "satterthwaite", lmerTest.limit = 40000, pbkrtest.limit = 0, rg.limit = 50000)

# relevance threshold of the plan: an effect below 10 % (ratio 0.91 ... 1.10) is negligible
REL_RATIO <- 1.10
REL_LOG10 <- log10(REL_RATIO)

# ---- factor levels (fixed order = fixed colours) ---------------------------------------------------------------------
LEV <- list(
  texture   = c("speckle", "DSC_0012", "DSC_0083", "beam_nat", "beam_led"),   # S, C1, C2, C3, C4 (textures not in
                                                                           # the data are dropped in 01_prepare.R)
  noise     = c("0", "2"),
  load      = c("UT", "PB", "DC"),
  level     = c("0.005", "0.02"),
  approach  = c("SS1", "SS2", "FF"),
  interp    = c("BL", "B3", "B5", "B7"),
  optimizer = c("LM", "GN"),
  criterion = c("ZNSSD", "SSD"),
  size      = c("17", "33", "65"),
  shift     = c("0", "0.1", "0.2", "0.3", "0.4", "0.5")
)
LAB <- list(
  approach = c(SS1 = "subset affine", SS2 = "subset quadratic", FF = "full-field Q4"),
  interp   = c(BL = "bilinear", B3 = "B-spline 3", B5 = "B-spline 5", B7 = "B-spline 7")
)
WP_FACTORS <- list(b1 = c("texture", "noise", "shift"), b2 = c("texture", "load", "level", "noise"))
# Error strata of the split-plot ANOVA: the texture realisation acts as "subject", crossed with the whole-plot factors
# (each realisation is used for every load/level/noise or shift/noise combination) -> repeated-measures form of the
# Error(realisation / pair_id) structure of the plan; the pair stratum is split into one error term per whole-plot
# factor combination (realisation x factor interactions).
ERR <- list(b1 = "Error(realisation / (noise * shift))", b2 = "Error(realisation / (load * level * noise))")
SP_FACTORS <- list(b1 = c("approach", "interp", "size"), b2 = c("approach", "interp", "optimizer", "criterion", "size"))

# ---- plotting --------------------------------------------------------------------------------------------------------
PAL <- c("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647")
theme_set(theme_minimal(base_size = 9) +
            theme(panel.grid.minor = element_blank(), panel.grid.major = element_line(colour = "#e6e6e6", linewidth = 0.3),
                  axis.line = element_line(colour = "#888888", linewidth = 0.3), strip.text = element_text(hjust = 0, face = "bold"),
                  legend.position = "bottom", plot.title = element_text(face = "bold", size = 10)))
scale_colour_fixed <- function(...) scale_colour_manual(values = PAL, ...)
scale_fill_fixed   <- function(...) scale_fill_manual(values = PAL, ...)

save_fig <- function(p, name, w = 18, h = 11) {
  ggsave(file.path(DIR_FIG, paste0(name, ".png")), p, width = w, height = h, units = "cm", dpi = 200, bg = "white")
  ggsave(file.path(DIR_FIG, paste0(name, ".pdf")), p, width = w, height = h, units = "cm", bg = "white")
  invisible(p)
}
save_tab <- function(x, name, digits = 5) {
  x <- as.data.table(x)
  num <- names(x)[vapply(x, is.numeric, logical(1))]
  if (length(num)) x[, (num) := lapply(.SD, signif, digits = digits), .SDcols = num]
  fwrite(x, file.path(DIR_TAB, paste0(name, ".csv")))
  invisible(x)
}
log_msg <- function(...) cat(format(Sys.time(), "%H:%M:%S"), sprintf(...), "\n")

# ---- statistics helpers ----------------------------------------------------------------------------------------------
gmean <- function(x) exp(mean(log(x[x > 0 & is.finite(x)])))

#' Split-plot ANOVA table with generalised eta squared.
#' @param fit  aov object with Error(realisation / pair_id)
#' Generalised eta^2 (Olejnik & Algina 2003; Bakeman 2005) for designs where all factors are manipulated:
#'   eta2G = SS_effect / (SS_effect + sum of the error SS of all strata)
#' share = SS_effect / SS_total.
splitplot_table <- function(fit) {
  s <- summary(fit)
  rows <- list()
  for (st in names(s)) {
    tab <- as.data.frame(s[[st]][[1]])
    tab$term <- trimws(rownames(tab))
    tab$stratum <- sub("^Error: ", "", st)
    rows[[st]] <- tab
  }
  tab <- rbindlist(rows, use.names = TRUE, fill = TRUE)
  setnames(tab, c("Df", "Sum Sq", "Mean Sq", "F value", "Pr(>F)"), c("df", "SS", "MS", "F", "p"), skip_absent = TRUE)
  ss_err <- sum(tab[term == "Residuals", SS])
  ss_tot <- sum(tab$SS)
  tab[, eta2G := ifelse(term == "Residuals", NA_real_, SS / (SS + ss_err))]
  tab[, share := SS / ss_tot]
  tab[, n_fac := 1L + lengths(regmatches(term, gregexpr(":", term)))]
  tab[term == "Residuals", n_fac := NA_integer_]
  setcolorder(tab, c("stratum", "term", "n_fac", "df", "SS", "MS", "F", "p", "eta2G", "share"))
  tab[order(-eta2G)]
}

#' Pareto chart of the largest generalised eta^2 values
eta_chart <- function(tab, title, n = 25) {
  d <- tab[term != "Residuals"][order(-eta2G)][seq_len(min(n, .N))]
  d[, term := factor(term, levels = rev(term))]
  d[, n_fac := factor(n_fac)]
  ggplot(d, aes(eta2G, term, fill = n_fac)) + geom_col(width = 0.7) +
    geom_vline(xintercept = c(0.01, 0.06, 0.14), linetype = "dotted", colour = "#999999") +
    scale_fill_fixed(name = "interaction order") + labs(x = expression(generalised ~ eta^2), y = NULL, title = title)
}

#' Fixed-effect formula with the selected terms plus all their lower-order margins (hierarchy principle)
hierarchical_terms <- function(terms, ref = NULL) {
  out <- character()
  for (t in terms) {
    f <- strsplit(t, ":", fixed = TRUE)[[1]]
    if (!is.null(ref)) f <- f[order(match(f, ref))]
    for (k in seq_along(f)) out <- c(out, apply(combn(f, k), 2, paste, collapse = ":"))
  }
  out <- unique(out)
  out[order(lengths(strsplit(out, ":", fixed = TRUE)), out)]
}

#' contrasts of an emmGrid as ratios (back-transformed from log10) with CI
ratio_table <- function(emm_contrast, level = 0.95) {
  d <- as.data.table(summary(emm_contrast, infer = c(TRUE, TRUE), level = level))
  lc <- grep("lower|LCL", names(d), value = TRUE)[1]
  uc <- grep("upper|UCL", names(d), value = TRUE)[1]
  d[, `:=`(ratio = 10^estimate, ratio_lo = 10^get(lc), ratio_hi = 10^get(uc))]
  d
}
