:github_url: https://github.com/ros-controls/ros2_control/blob/{REPOS_FILE_BRANCH}/hardware_interface/doc/realtime_hardware_components.rst

.. _realtime_hardware_components:

Making a Hardware Component Real-Time Safe
==========================================

A hardware component is considered real-time safe if we can guarantee that all its functions that run inside the control loop finish within the controller manager cycle.
This must also be true when a message is late, a cable is unplugged, or the robot reports a fault.

| For the background, see the ROS 2 design article `Introduction to Real-time Systems`_.

This guide explains how to choose a design for the communication protocol of your robot and how to diagnose overruns.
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

Waiting
  Set a short timeout, or use a non-blocking call.

Slow work
  Move service calls, connection setup and ``sleep`` to a separate thread.

Memory allocation
  It `can take an unknown time <Introduction to Real-time Systems_>`_. Allocate memory in ``on_configure()``.

Locks
  Do not wait for a mutex that another thread can hold for a long time. Use ``try_lock``, ``std::atomic``, or a buffer from `realtime_tools`_.

Logging
  Each message `locks a global mutex <rclcpp logging_>`_. Do not log in every cycle. Use a state interface instead.

Interface access by name
  It `waits for a lock <hardware component interface_>`_. Get the interface handles in ``on_configure()``, and use them with the last argument set to ``false``.

Choosing a design
-----------------

Two questions decide which design fits your robot:

#. **Who sets the clock?** With a streaming protocol, the robot sends its state at a fixed rate and expects a new command in every cycle.
   With a request-reply protocol, the robot only answers when the driver asks.
#. **How long can one exchange take?** Use the longest time, not the average.

Wait for the next robot message
  For a streaming protocol, if the control loop can follow the clock of the robot.
  ``read()`` takes the newest message that has already arrived. If there is none, it waits for the next one, but not longer than a timeout. ``write()`` sends the reply.
  Check the timeout of your library, because it can be too long, for example `1 s in libfranka <libfranka timeout_>`_.
  If you cannot change it, run the component with ``is_async="true"``.
  The loop only follows the robot in every cycle if the controller manager does not sleep on its own clock. See the settings in the `code example <Wait for the next robot message_>`_.
  Example for ``read()``: `Franka <Franka read_>`_.

Send now, receive in the next cycle
  For a request-reply protocol, if the request can be sent without waiting.
  ``write()`` sends the request, and a later ``read()`` takes the reply without waiting.
  Example: `Kinova <Kinova read_>`_.

Exchange the data in a separate thread
  For a streaming protocol, if the control loop keeps its own clock. Also for a slow exchange, for example on a serial bus.
  A thread of the driver or of the vendor library receives the data, and ``read()`` only copies the latest data from the buffer.
  Example: `FANUC <FANUC client_>`_.

Request and wait for the reply
  For a request-reply protocol, if the library always waits for the reply, for example from a PLC.
  Run the component with ``is_async="true"``, and send one request for all values.
  Set a short timeout yourself, because the default can be several seconds, for example `5 s in open62541 <open62541 timeout_>`_.
  Example for one request: `OPC UA <OPC UA read_>`_.

.. note::
  With ``is_async="true"``, ``read()`` and ``write()`` run in their own thread. This protects the control loop from a slow robot, but it does not make the robot faster.
  Controllers can then get the same state more than once. See :ref:`asynchronous_components`.

.. warning::
  Be careful with ``on_error()``: it runs in the control loop, also for asynchronous components.
  Do not close the connection or reset a fault there directly, because these calls can block.
  ``on_cleanup()`` is not called after an error.
  Offload blocking calls to another thread: the control loop only sets a request, and the other thread executes it. Example: `Kinova <Kinova worker_>`_.

Design patterns
---------------

The examples are shortened. ``socket_``, ``client_``, ``packet_``, ``update_states()`` and ``make_command()`` stand for the code of your driver.

Wait for the next robot message
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. code-block:: cpp

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    // Takes the newest message, or waits for the next one until the timeout
    if (!socket_.receive(packet_, read_timeout_))
    {
      return hardware_interface::return_type::ERROR;
    }
    update_states(packet_);
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    // Sends the reply to the message from read()
    return socket_.send(make_command(packet_)) ? hardware_interface::return_type::OK
                                               : hardware_interface::return_type::ERROR;
  }

It is the only component that waits
  Run it synchronously, and set ``hardware_synchronization.expect_blocking_read_write`` to ``true`` in the :ref:`controller manager <controller_manager_userdoc>`.
  The robot then sets the clock of the control loop.

There are other components
  Use ``is_async="true"`` with ``scheduling_policy="self_paced"``. See :ref:`asynchronous_components`.
  The component then follows the robot in its own thread.

.. note::
  ``read()`` is also called in the ``inactive`` state, but ``write()`` is not.
  Check what your robot does if it gets no reply in this state.

Send now, receive in the next cycle
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. code-block:: cpp

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    // Gets the newest reply and drops the older ones. Does not wait.
    // Without a new reply, packet_ keeps the last one.
    socket_.try_receive_latest(packet_);

    // One request per cycle: the difference is the age of the state in cycles
    if (sent_sequence_ - packet_.sequence > max_age_cycles_)
    {
      return hardware_interface::return_type::ERROR;
    }
    update_states(packet_);
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    // If this fails, the age check in read() detects the missing reply
    socket_.try_send(make_command(++sent_sequence_));
    return hardware_interface::return_type::OK;
  }

Reply time
  If the reply arrives before the next ``read()``, the state is one cycle old. If it arrives later, the state is older.

First state
  Read the first state in ``on_activate()``, and set its sequence number to ``sent_sequence_`` there.

.. note::
  In the ``inactive`` state, ``write()`` is not called. No request is sent, and the state is not updated.

Exchange the data in a separate thread
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. code-block:: cpp

  realtime_tools::RealtimeTripleBuffer<Packet> states_;
  std::atomic<bool> connected_{true};

  // Thread of the driver, the only writer
  void receive_loop()
  {
    while (!stop_ && connected_)
    {
      if (socket_.receive(packet_, receive_timeout_))
      {
        states_.write_buffer() = packet_;
        states_.publish();
      }
      else
      {
        connected_ = false;
      }
    }
  }

  // Control loop, the only reader
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!connected_)
    {
      return hardware_interface::return_type::ERROR;
    }
    update_states(states_.read());  // the latest state, without waiting
    return hardware_interface::return_type::OK;
  }

Lost connection
  The thread detects it with the receive timeout, and ``read()`` returns the error.

First sample
  Wait for it in ``on_configure()``, with a timeout. Otherwise the first ``read()`` returns the initial values of the buffer.

Commands
  Use a second buffer if the thread also sends the commands. In this direction, ``write()`` is the only writer.

Thread priority
  A new thread `inherits the priority <inheritsched_>`_ of the thread that creates it. Set the priority yourself.

Request and wait for the reply
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. code-block:: cpp

  // on_configure(): do not use the default timeout of the library
  client_.set_timeout(request_timeout_);

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    // One request for all values. Waits for the reply, but not longer than the timeout.
    if (!client_.read_all(values_))
    {
      return hardware_interface::return_type::ERROR;
    }
    update_states(values_);
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    return client_.write_all(make_command(values_)) ? hardware_interface::return_type::OK
                                                    : hardware_interface::return_type::ERROR;
  }

Run the component in its own thread:

.. code-block:: xml

  <ros2_control name="plc" type="system" is_async="true" rw_rate="50">
    <properties>
      <async scheduling_policy="detached"/>
    </properties>
    ...
  </ros2_control>

Rate
  Choose ``rw_rate`` so that both requests normally fit into one period. See :ref:`different_update_rates_userdoc`.

Timeout
  Keep it short, also in an asynchronous component. After an error, the control loop `waits until the running cycle of the component is finished <pause async_>`_.

Diagnosing overruns
-------------------

An overrun means that one control loop cycle takes longer than its period.
The controller manager then prints a warning with the read, update and write time of this cycle.

It also publishes the execution time and the periodicity of each hardware component and controller:

* ``~/statistics``: all values. See :doc:`introspection <../../doc/introspection>`.
* ``/diagnostics``: a summary with ``OK``, ``WARN`` or ``ERROR``

Look at the maximum execution time, not only at the average. A rare blocking call is hardly visible in the average.

The `ROSCon 2026 workshop`_ explains these tools step by step, with slides and hands-on exercises.

Testing the hardware component
------------------------------

Test the component with the real robot and the update rate that you want to use. Look at the maximum execution times during each test.

.. warning::
  The robot can stop suddenly during these tests. Keep people away from it, and start at low speed.

#. **Normal operation:** let the robot move for a longer time. No overrun warnings appear.
#. **Controller switch:** start and stop controllers while other components are active. The control loop does not stop.
#. **Lost connection:** unplug the network cable while the robot is active. The component reports an error after the time that you have set, and the control loop continues.
#. **Reconnect:** plug the cable in again, then configure and activate the component. The robot does not jump. Repeat this several times.
#. **Robot fault:** trigger a fault, for example a protective stop. The control loop continues.

.. _Introduction to Real-time Systems: https://design.ros2.org/articles/realtime_background.html
.. _resource manager: https://github.com/ros-controls/ros2_control/blob/de1587458fb5526200b6f8d713e3703c29bb1e46/hardware_interface/src/resource_manager.cpp#L2343-L2660
.. _controller manager: https://github.com/ros-controls/ros2_control/blob/de1587458fb5526200b6f8d713e3703c29bb1e46/controller_manager/src/controller_manager.cpp#L2545-L2580
.. _realtime_tools: https://control.ros.org/rolling/doc/realtime_tools/doc/index.html
.. _rclcpp logging: https://github.com/ros2/rclcpp/blob/e116786d4a1b01d0e39deff3b6515437dc897138/rclcpp/src/rclcpp/context.cpp#L125-L135
.. _hardware component interface: https://github.com/ros-controls/ros2_control/blob/de1587458fb5526200b6f8d713e3703c29bb1e46/hardware_interface/include/hardware_interface/hardware_component_interface.hpp#L312-L351
.. _Kinova worker: https://github.com/b-robotized-forks/ros2_kortex/blob/a930575454412ae3640ef38271251b6fb444e340/kortex_driver/src/hardware_interface.cpp#L729-L803
.. _Kinova read: https://github.com/b-robotized-forks/ros2_kortex/blob/a930575454412ae3640ef38271251b6fb444e340/kortex_driver/src/hardware_interface.cpp#L1400-L1420
.. _Franka read: https://github.com/b-robotized-forks/franka_ros2/blob/31cf94c7b17582cb7afdab4d8efd467113117cf5/franka_hardware/src/franka_hardware_interface.cpp#L366-L404
.. _FANUC client: https://github.com/b-robotized-forks/fanuc_driver/blob/01bad3feba4f91b4fd0fbd0c76581a312fb23519/fanuc_libs/fanuc_client/src/fanuc_client.cpp#L179-L240
.. _OPC UA read: https://github.com/b-robotized/ros2_opc_ua/blob/b1d22e40e5ababa82720ee53e9262e1e9a740bf4/opcua_hardware_interface/src/opcua_hardware_interface.cpp#L624-L650
.. _libfranka timeout: https://github.com/b-robotized-forks/libfranka/blob/4ea75145a177421b4ea1114b683da20586d55c8b/src/network.h#L25-L33
.. _open62541 timeout: https://github.com/open62541/open62541/blob/fc97330b18bb42766060d35a3c7d8ef0f50b8798/plugins/ua_config_default.c#L2190
.. _pause async: https://github.com/ros-controls/realtime_tools/blob/2dac4a014d501fe96f3e071a880c85159e4a8dc3/realtime_tools/include/realtime_tools/async_function_handler.hpp#L457-L472
.. _ROSCon 2026 workshop: https://control.ros.org/rolling/doc/resources/roscon2026_workshop.html
.. _inheritsched: https://man7.org/linux/man-pages/man3/pthread_attr_setinheritsched.3.html
