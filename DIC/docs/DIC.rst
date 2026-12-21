===================
 DIC
===================

=============== ========================================================================================================
**Summary**:    :pluginsummary:`DIC`
**Type**:       :plugintype:`DIC`
**License**:    :pluginlicense:`DIC`
**Platforms**:  Windows, Linux
**Devices**:    Implementation of Algorithms for Digital Image Correlation
**Author**:     :pluginauthor:`DIC`
=============== ========================================================================================================

Overview
========

.. pluginsummaryextended::
    :plugin: DIC

Initialization
==============

The following parameters are mandatory or optional for initializing an instance of this plugin:

    .. plugininitparams::
        :plugin: DIC


Changelog
==========

* itom setup 1.2.0: Release

Changes 2026
============

* Intensity interpolation: ``interpolAlgo`` 1/2/3 are now cubic/quintic/septic B-splines (exact interpolation,
  recursive prefilter, analytic gradients; Unser 1999, Thevenaz et al. 2000). The former Hermite patches (CPU and
  CUDA) were removed: their node derivatives came from a 3x3 Scharr filter, which caused x/y cross-talk and
  sub-pixel bias of 0.1-0.3 px on fine speckle, and the quintic/heptic variants were faulty (index and
  initialisation errors). The ``& 14`` mask that mapped bicubic to bilinear was removed. CMake option
  ``DIC_DOUBLE_PRECISION`` selects double instead of float storage of the spline coefficients (arithmetic is
  always double); CUDA is used for bilinear interpolation only.
* Subset and full-field solver: consistent Gauss-Newton Hessian, Levenberg-Marquardt with Marquardt scaling
  (damping no longer accumulates after rejected steps), correct gain ratio (full-field used ``RVec(0)``),
  convergence based on the displacement change of accepted steps or on the undamped Gauss-Newton step,
  double-precision solve. New optional parameters: ``optimizer`` (0 LM, 1 Gauss-Newton), ``criterion``
  (0 ZNSSD, 1 SSD), ``shapeOrder`` (subset: 1 affine, 2 quadratic) and ``status`` (iterations, negative if
  not converged).
* Parallelisation (OpenMP, release builds with BUILD_OPENMP_ENABLE): subset DIC optimises the subsets in parallel;
  full-field DIC computes the element matrices and the trial-step criterion in parallel over the cells and solves the
  damped Gauss-Newton system with a sparse LDLT (SparseLU as fallback).
* Initial guess types 3 and 4: FFT cross-correlation now computed directly with OpenCV (doCalcInitialGuessCV) and in
  parallel over subsets / cells (about 7x faster single-threaded). Fixed in the former implementation: x and y swapped,
  out-of-range region index, regions outside the image.
* Convergence: in addition to the step criterion, a negligible relative decrease of the criterion (< 1e-8) with a step
  below 100 x threshold counts as converged (bilinear interpolation: the criterion has kinks at the pixel borders).
  Levenberg-Marquardt stagnation (damping > 1e12, no further decrease possible) counts as converged if the undamped
  Gauss-Newton step is below 100 x threshold, otherwise as not converged.
* Full-field: integer cell bounds (cells were one pixel wider than their spacing and overlapped).
* Full-field Q4 shape functions corrected (did not sum to 1, 1 px node offset between neighbouring cells).
* Image generation (``DICGenImages``): all load cases are defined as Lagrangian displacements u(X) and the
  generator inverts x = X + u(X) numerically, so ``displacementOnly`` returns the exact DIC reference (before,
  the formulas were applied as backward map, giving reference errors of the order u * grad(u)). Pure bending
  now uses the standard beam field (the former formula contained a sign(x y) discontinuity), rigid body
  motion uses area averaging like the other cases, optional Gaussian noise (``noiseSigma``, ``noiseSeed``).
* ``tests/dic_selftest.py``: synthetic self-test to run inside itom.
* Camera model for test images (``dicgui/cameraModel.py``, plain Python): continuous scene (synthetic speckle on a
  fine grid or a high-resolution image / RAW super-pixels), deformation by pre-image with the load cases of
  ``DICGenImages``, area integration over G x G sub-samples per pixel for reference and deformed image,
  heteroscedastic sensor noise and quantisation. Avoids the 'inverse crime' of spline-generated images. Selectable in
  the GUI (image generation page: Image Formation, Noise Sigma, Scene Samples per Pixel, Random Seed); test:
  ``tests/camera_model_test.py``.
* ``virtualExperiment``: code of the statistical evaluation of the DIC settings (design of experiments, itom driver, R
  analysis, DIC Challenge 2.0 verification), see ``virtualExperiment/README.md``.
