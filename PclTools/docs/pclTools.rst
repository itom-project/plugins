===================
 PclTools
===================

=============== ========================================================================================================
**Summary**:    :pluginsummary:`PclTools`
**Type**:       :plugintype:`PclTools`
**License**:    :pluginlicense:`PclTools`
**Platforms**:  Windows, Linux
**Author**:     :pluginauthor:`PclTools`
=============== ========================================================================================================

Overview
========

.. pluginsummaryextended::
    :plugin: PclTools

These filters are defined in the plugin:

.. pluginfilterlist::
    :plugin: PclTools
    :overviewonly:

Filters
==============

Detailed overview about all defined filters:

.. pluginfilterlist::
    :plugin: PclTools

Inliers of the fit filters
==========================

All fit filters use RANSAC: many models are calculated from small random samples of the points, and the model with the
largest number of inliers is chosen. All other points are outliers.

* Plane, line, circle and sphere: a point is an inlier if its distance from the model is smaller than
  ``distanceThreshold``.
* Cylinder and cone, ``inlierCriterion = 0`` (default, definition of PCL): a point is an inlier if

  ``(1 - normalDistanceWeight) * distance + normalDistanceWeight * angle < distanceThreshold``

  where ``angle`` is the angle in rad between the normal of the point and the normal of the model. A length and an angle
  are added, therefore the result depends on the unit of the coordinates. Example with a weight of 0.1: a threshold of
  0.3 (coordinates in micrometres) practically ignores the normals, the same threshold in millimetres (0.0003) only
  allows an angle of 0.17 degrees.
* Cylinder and cone, ``inlierCriterion = 1``: a point is an inlier if its distance is smaller than ``distanceThreshold``
  and the angle between the normals is not larger than ``maxNormalAngleDeg``. With 90 degrees (default) the normals are
  only used to calculate the models from the samples.

Two more parameters are important for reproducible results:

* ``probability``: PCL stops when a sample without outliers was probably found. If most points are inliers, this is the
  case after a few iterations, and the result varies from call to call. With ``probability = 1.0`` all ``maxIterations``
  iterations are run.
* ``maxRefinements``: PCL fits the model to the inliers and selects the inliers only once (``optimizeParameters = 1``).
  With ``maxRefinements > 0`` this is repeated until the inliers do not change any longer.

Example for a cylinder with coordinates in micrometres::

    point, direction, radius, inliers = algorithms.pclFitCylinder(
        cloudWithNormals, (2, 50), distanceThreshold=0.3, maxIterations=200, probability=1.0,
        inlierCriterion=1, maxNormalAngleDeg=20, maxRefinements=50)

Access to the inliers: tuple or dataObject
------------------------------------------

All fit filters give the indices of the inliers in the input point cloud. They can be accessed in two ways:

* As **tuple** (default): the last output of the filter is a tuple of int. This is convenient for small point clouds::

    point, direction, radius, inliers = algorithms.pclFitCylinder(
        cloudWithNormals, (2, 50), distanceThreshold=0.3)
    numberOfInliers = len(inliers)

* As **dataObject**: pass a dataObject as optional parameter ``inliersObj``. The filter changes it to the size 1 x N and
  the type int32 and writes the indices into it. The tuple is empty in this case. This is recommended for large point
  clouds, because a data object is faster and needs less memory (one million inliers: 4 MB instead of 36 MB)::

    inliers = dataObject()
    point, direction, radius, _ = algorithms.pclFitCylinder(
        cloudWithNormals, (2, 50), distanceThreshold=0.3, inliersObj=inliers)
    numberOfInliers = inliers.shape[1]
    index = np.asarray(inliers)[0]  # numpy array, for example to select points: xyz[index]

If no model is found, the filter raises an error and the data object is not changed. The parameter ``inliersObj`` must be
omitted, not set to None, if the tuple is wanted. For pclFitModelDObj, the indices refer to the point cloud that is
created internally from the valid points of the input object.

Changelog
==========

* itom setup 1.2.0: This plugin has been compiled using the PCL 1.6.0
* itom setup 2.0.0: This plugin has been compiled using the PCL 1.8.0
* itom setup 2.1.0: This plugin has been compiled using the PCL 1.8.0
* itom setup 2.2.0: This plugin has been compiled using the PCL 1.8.0
* itom setup 3.0.0: This plugin has been compiled using the PCL 1.8.0
* itom setup 3.1.0: This plugin has been compiled using the PCL 1.8.0
* itom setup 3.2.1: This plugin has been compiled using the PCL 1.8.0
* itom setup 4.0.0: This plugin has been compiled using the PCL 1.8.0
* itom setup 4.1.0: This plugin has been compiled using the PCL 1.8.0
* itom setup 4.1.0: This plugin has been compiled using the PCL 1.8.0
* itom setup 4.3.0: This plugin has been compiled using the PCL 1.12.0
* itom setup 5.0.0: This plugin has been compiled using the PCL 1.15.1. Plugin version 2.0.0 (incompatible change):
  the output parameter 'inliers' of the fit filters (pclFitModel, pclFitModelDObj, pclFitPlane, pclFitLine,
  pclFitCircle2D, pclFitCircle3D, pclFitSphere, pclFitCylinder, pclFitCone) is an array with the indices of the
  inliers in the input point cloud (as returned by PCL) instead of the number of inliers. The number of inliers
  is the length of this array, e.g. ``len(inliers)``.
* itom setup 5.0.0, plugin version 2.1.0: new optional parameters of the fit filters for the definition of the inliers
  (inlierCriterion, maxNormalAngleDeg, maxRefinements), see `Inliers of the fit filters`_, and for the indices of the
  inliers as data object (inliersObj). The default values give the same results as before.
