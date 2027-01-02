=====================
 Fringe Proj Calib
=====================

=============== ========================================================================================================
**Summary**:    :pluginsummary:`FringeProjCalib`
**Type**:       :plugintype:`FringeProjCalib`
**License**:    :pluginlicense:`FringeProjCalib`
**Platforms**:  Windows, Linux
**Author**:     :pluginauthor:`FringeProjCalib`
=============== ========================================================================================================

Overview
========

.. pluginsummaryextended::
    :plugin: FringeProjCalib

Calibration of cameras and projectors for fringe projection, and reconstruction of 3D points from phase maps.
The plugin works with two cameras, with one camera and the projector, or with all three devices together.

These filters are defined in the plugin:

.. pluginfilterlist::
    :plugin: FringeProjCalib
    :overviewonly:

Typical workflow
================

1. **calcObjGrid** detects the points of a planar target and assigns them to the grid of the target.
2. **calibRigid** calibrates all cameras and the projector together. Every device has one constant pose relative to the
   first device, which is common to all views of the target. A single camera can be calibrated with **estimateIntExt**.
3. **reconstruct2Cams** or **reconstruct3Cams** calculate the height map from the absolute phase maps. The phase maps must
   be undistorted with the calibrated distortion coefficients before.

If the target has circles instead of a checkerboard, pass the radius of the circles. The centre of an imaged circle is not the
image of its centre. This is corrected iteratively after a first calibration.

Automatic detection of the target
---------------------------------

**calcObjGrid** and **calcObjGridV2** find the points, the origin and the axes in the camera image, if empty data objects are
passed:

.. code-block:: python

    points = dataObject()
    coordSys = dataObject()
    grid = dataObject()
    filter("calcObjGrid", points, coordSys, grid, markerSizeX = 24, markerSizeY = 24, image = cameraImage)

* The target has dark rings or dots on a bright background, or it is a checkerboard (targetType = 1).
* Three markers define the axes: one at the origin, one two fields further on the x-axis and one two fields further on the y-axis
  (1 to 4 fields are possible, the same number on both axes). Seen in the image, y is counter-clockwise from x. The markers are
  rings with another thickness or diameter, or dots in the squares of a checkerboard.
* **points** returns the detected points and **coordSys** the positions of the markers. Both can still be given by the user. If only
  **coordSys** is given, the points are detected and the axes are taken from the user.
* If one marker is hidden, the other two are used and a warning is returned. If the markers are not found, the axes follow the
  directions of the image and the origin is in the middle of the visible points. This is also reported by a warning, because the
  origin can then be different in every view. Do not use such views together in **calibRigid** without checking them.
* The grid may be incomplete. Points, whole rows and also the origin may be missing. A warning is returned if less than 70 % of the
  points fit to the grid, or if less than 12 points were found. Skip such views.
* Rings that are partly covered or cut by the border of the image are discarded, because their centre would be wrong.
* The centre of a ring is the mean of the centres of its outer and inner edge. For the correction of the circle centres
  (**circleRadius**) use sqrt((ri^2 + ro^2) / 2) with the inner radius ri and the outer radius ro.

Free-form correction of the projector
-------------------------------------

Lenses of common projectors are used off axis, and the usual distortion model does not always describe them completely. This
is visible as a bent flat plate if one camera and the projector are used. With two cameras it has nearly no influence.
The optional free-form correction describes the remaining smooth deviations. It is off by default.

1. Add 16 to **flags** of **calibRigid** and pass an empty data object as **freeForm**.
2. Undistort the phase maps with the calibrated distortion coefficients as usual.
3. Pass **freeForm** to **reconstruct3Cams** (parameter **freeFormProjector**), or to **reconstruct2Cams** (parameter
   **freeForm2**) if the second device is the projector.

.. code-block:: python

    freeForm = dataObject()
    filter("calibRigid", gridPts, A, dist, rRel, tRel, r, t, flags = 7 + 16, freeForm = freeForm)
    filter("reconstruct3Cams", A, rRel, tRel, phase1, phase2, phaseProj, z, p0, p1, steps, 6, devices = 5,
        freeFormProjector = freeForm)

Use at least 15 views of the target that cover the whole measurement area. With fewer views, **calibRigid** returns a warning.
Check the result with a flat plate that was not used in the calibration.

Target that is not exact (full bundle adjustment)
-------------------------------------------------

**calibRigid** optimises the lenses, the relative poses and the poses of the target together. The target points themselves are
fixed at their nominal positions. If the target is not exact, for instance printed on paper, its errors end up in the
calibration. Add 32 to **flags** to estimate the positions of the target points, too. It is off by default.

.. code-block:: python

    points = dataObject()
    filter("calibRigid", gridPts, A, dist, rRel, tRel, r, t, flags = 7 + 32, targetPoints = points)

**targetPoints** returns the nominal and the estimated position of every point. **targetTolerance** is the expected error of the
target points; they are held close to their nominal positions, so that the scale is kept on average.

* Use it for printed targets, with at least 9 views of clearly different tilt. With fewer views, **calibRigid** returns a warning.
* Do not use it for an exact target. There it does not help, and flat plates may come out less flat.
* It can be combined with the free-form correction (flags = 7 + 16 + 32).

The absolute phase maps can be calculated with the plugin **FringeProj**.

Details
==============

Detailed overview about all defined algorithms:

.. pluginfilterlist::
    :plugin: FringeProjCalib
