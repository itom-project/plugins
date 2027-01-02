============================
 Uhl stages (register based)
============================

=============== ========================================================================================================
**Summary**:    :pluginsummary:`UhlRegister`
**Type**:       :plugintype:`UhlRegister`
**License**:    :pluginlicense:`UhlRegister`
**Platforms**:  Windows, Linux
**Devices**:    Stages from Uhl (also compatible with Lang)
**Author**:     :pluginauthor:`UhlRegister`
=============== ========================================================================================================

Overview
========

.. pluginsummaryextended::
    :plugin: UhlRegister

Initialization
==============

The following parameters are mandatory or optional for initializing an instance of this plugin:

    .. plugininitparams::
        :plugin: UhlRegister

Parameters
===========

**accel**: {float}

**async**: {int}

**comPort**: {int}, read-only
    The current com-port ID of this specific device. -1 means undefined

**inversex**: {int}

**inversey**: {int}

**inversez**: {int}

**joyenabled**: {int}
    Enabled/disabled Joystick. Default: enabled

**name**: {str}, read-only

**numaxis**: {int}, read-only

**speed**: {float}

**timeout**: {float}
    timeout for axes movements in seconds

Jog
===

In the toolbox, activate **Jog** in the group *Relative Positioning*. The buttons x, y and z then move the axis with the
given speed as long as they are pressed. Without **Jog**, each click moves the axis by the step size.

* The controller has no command for an endless movement. The plugin sends the axis to a far target and aborts the movement
  when the button is released. One movement lasts at most 20 seconds, then the button has to be pressed again.
* The axis also stops if the toolbox is hidden, if another program is activated or if the user interface does not respond for
  0.5 seconds. If the whole itom process ends unexpectedly, the axis only stops at the target or at the end switch.
* The plugin does not know any limits of the travel range except for the end switches of the stage.
* The displayed position is updated after the stop.

Changelog
=========

* 1.2.0: jog added to the toolbox
