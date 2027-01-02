===================
 DslrRemote2
===================

=============== ========================================================================================================
**Summary**:    :pluginsummary:`DslrRemote2`
**Type**:       :plugintype:`DslrRemote2`
**License**:    :pluginlicense:`DslrRemote2`
**Platforms**:  Windows
**Devices**:    Control Digital Mirror Relex Cameras remotely via the Itom LibUSB Plugin.
**Author**:     :pluginauthor:`DslrRemote2`
=============== ========================================================================================================

Overview
========

.. pluginsummaryextended::
    :plugin: DslrRemote2


Initialization
==============

The following parameters are mandatory or optional for initializing an instance of this plugin:

    .. plugininitparams::
        :plugin: DslrRemote2

Dependencies
============

* `libusb <https://github.com/libusb/libusb>`_ (LGPL 2.1 or later): access to the USB devices.
* `libptp2 <https://github.com/emsi/libptp2>`_ (GPL 2 or later): implementation of the Picture
  Transfer Protocol (PTP).

Both libraries are built by the externals of the itom project (submodule ``external``). To build
the plugin without them, set the CMake variables **LibUSB_DIR** and **libptp2_DIR**.

Licensing
=========

This plugin is licensed under the GNU General Public License, version 3 or later (GPL), since it
uses libptp2 and contains code of its program ``ptpcam``, which are licensed under the GPL.


Changelog
==========

* itom setup 2.1.0: Release
* itom setup 5.0.0: The license was changed from LGPL to GPL 3.0 or later. libptp2 is not part of the plugin any more, it is built by the externals of the itom project.
