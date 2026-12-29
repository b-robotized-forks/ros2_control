:github_url: https://github.com/ros-controls/ros2_control/blob/{REPOS_FILE_BRANCH}/hardware_interface/doc/realtime_hardware_components.rst

.. _realtime_hardware_components:

Making a Hardware Component Real-Time Safe
==========================================

A hardware component is considered real-time safe if we can guarantee that all its functions that run inside the control loop finish within the controller manager cycle.
This must also be true when a message is late, a cable is unplugged, or the robot reports a fault.    

| For the background, see the ROS 2 design article `Introduction to Real-time Systems`_.

This guide explains how to choose a design for the communication protocol of your robot and how to handle timeouts and lost connections.
It assumes that you know how to :ref:`write a hardware component <writing_new_hardware_component>`.

| For the real-time setup of the computer, see the *Determinism* section of the :ref:`controller manager documentation <controller_manager_userdoc>`.

Real-time rules
---------------

Functions that run in the control loop
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

In every cycle, the control loop calls ``read()``, ``update()`` and ``write()``. All hardware components and controllers share this time.

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Function
     - Runs in the control loop
   * - ``read()``, ``write()``
     - Always. With ``is_async="true"``, they run in the thread of the component.
   * - ``on_error()``
     - If ``read()`` or ``write()`` fails, also for asynchronous components
   * - ``on_deactivate()``
     - If ``write()`` returns ``DEACTIVATE``
   * - ``prepare_command_mode_switch()``
     - If a hardware error or ``DEACTIVATE`` stops controllers
   * - ``perform_command_mode_switch()``
     - Same as above, or if ``activate_asap`` is used
   * - ``on_configure()``, ``on_activate()``, ``on_cleanup()``
     - No

.. warning::
  While one component changes its state, the resource manager is locked, and the control loop skips ``read()`` and ``write()`` of **all** components.
  For example, if ``on_activate()`` of a gripper takes two seconds, the robot arm gets no commands for two seconds.

See the code of the `resource manager`_ and the `controller manager`_ for details.

What to avoid in these functions
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

* **Waiting for a message without a short timeout.** Set a short timeout yourself, or use a non-blocking call.
* **Service calls, connection setup and** ``sleep``. Move them to a separate thread.
* **Memory allocation**, for example growing a ``std::vector``. `It can take an unknown time <Introduction to Real-time Systems_>`_. Allocate the memory in ``on_configure()``.
* **A mutex that another thread can hold for a long time.** Use ``try_lock``, ``std::atomic``, or a buffer from `realtime_tools`_.
* **Log messages in every cycle.** Logging `locks a global mutex <rclcpp logging_>`_. Use a state interface, or log from a separate thread.
* **Access to interfaces by name**, for example ``set_state(name, value)``. It `waits for a lock <hardware component interface_>`_. Get the interface handles in ``on_configure()``, and pass ``false`` as the last argument so that the call does not wait.

.. _Introduction to Real-time Systems: https://design.ros2.org/articles/realtime_background.html
.. _resource manager: https://github.com/ros-controls/ros2_control/blob/de1587458fb5526200b6f8d713e3703c29bb1e46/hardware_interface/src/resource_manager.cpp#L2343-L2660
.. _controller manager: https://github.com/ros-controls/ros2_control/blob/de1587458fb5526200b6f8d713e3703c29bb1e46/controller_manager/src/controller_manager.cpp#L2545-L2580
.. _realtime_tools: https://control.ros.org/rolling/doc/realtime_tools/doc/index.html
.. _rclcpp logging: https://github.com/ros2/rclcpp/blob/e116786d4a1b01d0e39deff3b6515437dc897138/rclcpp/src/rclcpp/context.cpp#L125-L135
.. _hardware component interface: https://github.com/ros-controls/ros2_control/blob/de1587458fb5526200b6f8d713e3703c29bb1e46/hardware_interface/include/hardware_interface/hardware_component_interface.hpp#L312-L351
