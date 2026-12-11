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
