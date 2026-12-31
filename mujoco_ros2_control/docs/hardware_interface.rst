Hardware Interface Configuration
=================================

Plugin
------

The MuJoCo hardware interface is shipped as a ``ros2_control`` plugin.
Specify it in your URDF and point to a valid MJCF on launch:

.. code-block:: xml

   <ros2_control name="MujocoSystem" type="system">
     <hardware>
       <plugin>mujoco_ros2_control/MujocoSystemInterface</plugin>

       <!-- Path to the MuJoCo scene XML -->
       <param name="mujoco_model">$(find my_description)/description/scene.xml</param>

       <!-- Optional: load PID gains from a ROS parameters YAML file.
            Enables position/velocity PID control for velocity, motor, and custom actuators. -->
       <param name="pids_config_file">$(find my_description)/config/pids.yaml</param>

       <!-- Optional: override the Simulate App speed scaling.
            Allows running faster than real time (e.g. 5.0 = 500%). Omit or set <0
            to use the rate requested from the App window. -->
       <param name="sim_speed_factor">5.0</param>

       <!-- Optional: apply a named keyframe from the MJCF as the initial state.
            Has no effect if override_start_position_file is also set. -->
       <param name="initial_keyframe">optional_frame</param>

       <!-- Optional: load the full MuJoCo model state from a file saved via
            'Copy state' in the Simulate window. Mutually exclusive with initial_value
            on state interfaces. Ignored if the string is empty. -->
       <param name="override_start_position_file">$(find my_description)/config/start_positions.xml</param>

       <!-- Optional: topic from which the MJCF XML is read when mujoco_model is not set.
            Defaults to /mujoco_robot_description. -->
       <param name="mujoco_model_topic">/mujoco_robot_description</param>

       <!-- Optional: run the simulator without a GUI window. Defaults to false. -->
       <param name="headless">false</param>

       <!-- Optional: keep the physics in step with the control loop, so that every control period is simulated with the
            command computed for it. Defaults to true. -->
       <param name="sync_with_control">true</param>

       <!-- Optional: wall time in seconds that the physics waits for a command before the simulation runs freely.
            0 waits without a limit. Only used with sync_with_control. Defaults to 0.1. -->
       <param name="control_timeout">0.1</param>

       <!-- Optional: name of a body for the viewer camera to track on startup. When set, the
            camera starts in tracking mode instead of the default free camera. -->
       <param name="camera_tracked_body">base_link</param>

       <!-- Optional: how position PID controllers (from pids_config_file) compute their derivative term.
            "derivative_on_error" (default) lets the PID controller differentiate the position error itself
            from successive samples; "derivative_on_measurement" instead feeds it the negated feedback velocity
            directly. Velocity PID is unaffected either way. -->
       <param name="position_pid_type">derivative_on_error</param>

       <!-- Optional: name of a MuJoCo free joint whose odometry is published as a
            nav_msgs/Odometry message. -->
       <param name="odom_free_joint_name">floating_base_joint</param>
       <param name="odom_topic">/simulator/floating_base_state</param>
     </hardware>
   ...

Overriding parameters with ROS parameters
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The following ``<hardware><param>`` entries can also be set as a ROS parameter of the same name on the simulator node,
``mujoco_ros2_control_node``.
A ROS parameter takes precedence over the URDF value, so the URDF does not need to change per run.

.. list-table::
   :header-rows: 1
   :widths: 35 15 50

   * - Parameter
     - Type
     - Default when unset
   * - ``mujoco_model``
     - string
     - none (``mujoco_model_topic`` is used instead)
   * - ``mujoco_model_topic``
     - string
     - ``/mujoco_robot_description``
   * - ``headless``
     - bool
     - ``false``
   * - ``sync_with_control``
     - bool
     - ``true``
   * - ``control_timeout``
     - double
     - ``0.1`` (seconds of wall time, ``0`` for no limit)
   * - ``position_pid_type``
     - string
     - ``derivative_on_error``
   * - ``sim_speed_factor``
     - double
     - ``-1`` (use the rate requested from the App window)
   * - ``initial_keyframe``
     - string
     - empty (no keyframe)
   * - ``override_start_position_file``
     - string
     - empty (not used)
   * - ``camera_tracked_body``
     - string
     - empty (default free camera)
   * - ``odom_free_joint_name``
     - string
     - ``floating_base_joint``
   * - ``odom_topic``
     - string
     - ``/simulator/floating_base_state``

Either put it in the parameters file passed to ``ros2_control_node``:

.. code-block:: yaml

   mujoco_ros2_control_node:
     ros__parameters:
       headless: true
       sim_speed_factor: 2.0

or pass it on the command line:

.. code-block:: bash

   ros2 run mujoco_ros2_control ros2_control_node --ros-args -p headless:=true -p sim_speed_factor:=2.0

.. note::

   Only the parameters in the table above can be overridden. ``pids_config_file`` is read from the URDF only, because it
   is used to create the node that holds the ROS parameters. Per-joint, per-sensor and per-actuator ``<param>`` entries
   (for example ``mujoco_type`` or ``mujoco_sensor_name``) are URDF-only.
   ROS parameters are read once while the hardware is initialised, so they cannot be changed at runtime.

Due to compatibility requirements, a slightly modified ``ros2_control`` node is required.
It is the same executable and accepts the same parameters as the upstream node:

.. code-block:: python

   control_node = Node(
       # Use the node from this package
       package="mujoco_ros2_control",
       executable="ros2_control_node",
       output="both",
       parameters=[
           {"use_sim_time": True},
           controller_parameters,
       ],
   )

.. note::

   The custom node can be removed after the next ``ros2_control`` upstream release, which will include
   the required changes.

Synchronization with the control loop
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

By default the physics and the control loop run in lockstep. A command computed from the state at sim time ``t`` is applied
to every physics step from ``t`` to the end of that control period, and the physics never runs ahead on an old command.

The physics publishes ``/clock`` at most 1000 times per second (wall time) on average, unless the control node does not
use simulation time. For the steps in between, it updates the clock of the controller manager directly, so the control
loop also wakes up in time in a faster simulation. At the end of a control period the physics waits until ``write()``
has staged the next command. This works with any control node that uses simulation time.

While the control loop computes the command, the physics already computes the part of the next step that does not depend on
it. The result is identical to a plain ``mj_step()``. Models with the RK4 integrator, and simulations with a plugin that
changes the state in ``pre_step()``, compute the whole step after the command has arrived.

As a consequence, a control loop that needs longer than its period slows the simulation down instead of missing cycles.
If the control loop is silent for longer than ``control_timeout`` (wall time, 0.1 s by default), a warning is logged and
the simulation runs freely until the next command. Increase it if the control loop can take longer than that, for example
on a slow machine, or set it to ``0`` to always wait. The simulation then stands still if the control loop stops.
The simulation also runs freely until the first command arrives.

Set ``sync_with_control`` to ``false`` to let the simulation keep its speed regardless of the control loop.

A ``/clock`` message is dropped if the previous one is still being published. The control loop does not miss that step in
lockstep, because its clock is then updated directly. The total number of dropped messages is available as
``<hardware component name>.dropped_clock_messages`` in the
`introspection data of ros2_control <https://control.ros.org/master/doc/ros2_control/doc/introspection.html>`_, for example
to plot it in PlotJuggler or to print it with:

.. code-block:: bash

   ros2 topic echo /controller_manager/introspection_data/full

.. note::

   Synchronization and the introspection data are not available on Humble. If the ``rw_rate`` of the hardware component is
   set, it should divide the update rate of the controller manager.

Joints
------

Joints in the ``ros2_control`` interface are mapped to actuators defined in the MJCF, either directly or as transmission interfaces.
If a joint is listed in a ``<transmission>`` and also has an MJCF actuator driving a joint of the same name, the transmission is applied to both commands and states.
For example, a ``SimpleTransmission`` with ``mechanical_reduction`` 2.0 drives the actuator to twice the joint command and reports half the actuator position as the joint state.
A transmission actuator marked ``read_only="true"`` is one the transmission only reads, for instance a coupling input commanded through another transmission.
Claiming the transmission's joints does not change the control mode of a read-only actuator (requires a ``ros2_control`` version with ``ActuatorInfo::read_only``, not available on Humble).
The system supports different joint control modes based on the actuator type and available command interfaces.

MuJoCo's PD-level ``ctrl`` input is used for direct position, velocity, or effort control.
For velocity, motor, or custom actuators, a position or velocity PID is created if specified using ROS parameters.
Incompatible actuator-interface combinations trigger an error at startup.

Refer to MuJoCo's `actuation model <https://mujoco.readthedocs.io/en/stable/computation/index.html#geactuation>`_ for more information.

Only one type of MuJoCo actuator per-joint can be controllable at a time, and the type **cannot** be switched at runtime.
However, the active command interface can be switched dynamically, allowing control to shift between position, velocity, or effort as supported by the actuator type.

For example, a position-controlled joint in MJCF:

.. code-block:: xml

   <actuator>
     <position joint="joint1" name="joint1" kp="25000" dampratio="1.0" ctrlrange="0.0 2.0"/>
   </actuator>

Maps to the following ``ros2_control`` hardware interface:

.. code-block:: xml

   <joint name="joint1">
     <command_interface name="position"/>
     <!-- Initial values for state interfaces default to 0 if not specified -->
     <state_interface name="position">
       <param name="initial_value">0.0</param>
     </state_interface>
     <state_interface name="velocity"/>
     <state_interface name="effort"/>
   </joint>

**Supported modes between MuJoCo actuators and ros2_control command interfaces:**

.. list-table::
   :header-rows: 1
   :stub-columns: 1

   * - Command Interface
     - MuJoCo ``position``
     - MuJoCo ``velocity``
     - MuJoCo ``intvelocity``
     - MuJoCo ``motor``, ``general``, etc.
   * - **position**
     - Native support
     - Supported using PIDs
     - Supported using PIDs
     - Supported using PIDs
   * - **velocity**
     - Not supported
     - Native support
     - Native support
     - Supported using PIDs
   * - **effort**
     - Not supported
     - Not supported
     - Not supported
     - Native support

MuJoCo's ``intvelocity`` actuator integrates its ``ctrl`` input into an internal position setpoint. The input itself has
velocity semantics, so it maps natively to a ros2_control ``velocity`` command interface without changing the actuator's
integrated-velocity dynamics.

.. note::

   The ``torque`` and ``force`` command/state interfaces are semantically equivalent to ``effort`` and map to the same underlying data in the sim.

.. _joint_state_noise:

Joint State Noise
~~~~~~~~~~~~~~~~~

The MJCF standard has no attribute for joint-level noise, so each exported state interface takes its
standard deviation directly as a ``ros2_control`` joint parameter: ``position_noise_stddev``, ``velocity_noise_stddev``,
and ``effort_noise_stddev``. Each defaults to ``0`` (disabled) and is independent — set only the ones you need:

.. code-block:: xml

   <joint name="joint1">
     <command_interface name="position"/>
     <state_interface name="position"/>
     <state_interface name="velocity"/>
     <state_interface name="effort"/>
     <param name="position_noise_stddev">0.001</param>
     <param name="velocity_noise_stddev">0.01</param>
     <param name="effort_noise_stddev">0.5</param>
     <!-- "gaussian" (default) or "uniform", shared by all three fields above -->
     <param name="noise_distribution">gaussian</param>
   </joint>

As with :ref:`sensor noise <sensor_noise>`, noise is applied on every ``read()`` using its own RNG per
``ros2_control`` joint (seeded from ``std::random_device``; there is no seed parameter), and
``noise_distribution`` chooses the shape (``uniform`` draws from ``[-stddev*sqrt(3), stddev*sqrt(3)]``, so its
true standard deviation still matches the configured value). It only perturbs the exported
``HW_IF_POSITION``/``HW_IF_VELOCITY``/``HW_IF_EFFORT`` state read by controllers and broadcasters — MuJoCo's own
``qpos``/``qvel``/``qfrc_actuator`` are never written to directly.

.. note::

   ``position_noise_stddev`` and ``velocity_noise_stddev`` affect the built-in mujoco_ros2_control position/velocity
   PIDs if they are used - the noisy values get fed into those controllers, so the resulting control value is affected
   in that case. ``effort_noise_stddev`` does not affect anything about the mujoco side of the simulation directly, but
   shows up on ros2_control state interfaces.

.. _plugin_actuators:

Plugin Actuators
~~~~~~~~~~~~~~~~

Actuators driven by a `MuJoCo actuator plugin <https://mujoco.readthedocs.io/en/stable/programming/extension.html>`_ are detected automatically.
In these instances, the plugin owns the control loop, so the hardware interface does not apply its own PIDs or infer a control mode from the actuator's gain and bias parameters.
Instead, whichever command interface is declared in the ``ros2_control`` joint is written directly to the actuator's ``ctrl`` input.
It is entirely up to the plugin to know what to do with the control input.

For instance,

.. code-block:: xml

   <actuator>
     <plugin joint="joint1" name="joint1" plugin="mujoco.pid" instance="joint1_pid" actdim="2"/>
   </actuator>

.. code-block:: xml

   <joint name="joint1">
     <command_interface name="position"/>
     <state_interface name="position"/>
     <state_interface name="velocity"/>
   </joint>

Note that a MuJoCo actuator has a single ``ctrl`` input, and there is no mechanism to inform a plugin that a command mode has changed.
For this reason a joint driven by a plugin actuator must declare exactly one command interface; declaring more fails initialization with an error.
Users should understand the limitations and handle their own plugin implementations accordingly.

Grippers and Mimic Joints
--------------------------

Many robot grippers include mimic joints, where a single actuator drives the state of multiple joints.
In the current implementation, drivers require a motor-type actuator for joint control and state information.
Tendons and other non-standard joint types in an MJCF are not directly controllable through the drivers.

For parallel jaw mechanisms and similar mimic joints, we recommend combining tendon actuators with an equality constraint.
For example, from the test robot:

.. code-block:: xml

   <actuator>
     <position tendon="split" name="gripper_left_finger_joint" kp="1000" dampratio="3.0" ctrlrange="-0.09 0.005"/>
   </actuator>
   <tendon>
     <fixed name="split">
       <joint joint="gripper_left_finger_joint" coef="0.5"/>
       <joint joint="gripper_right_finger_joint" coef="-0.5"/>
     </fixed>
   </tendon>
   <equality>
     <joint joint1="gripper_left_finger_joint" joint2="gripper_right_finger_joint" polycoef="0 -1 0 0 0" solimp="0.95 0.99 0.001" solref="0.005 1"/>
   </equality>

The tendon name matches the controllable joint in the ``ros2_control`` configuration.
The drivers expose control and state for that single joint, while the simulation enforces the mimic constraint internally.

Sensors
-------

The hardware interface supports force-torque sensors (FTS), inertial measurement units (IMUs), pose sensors, and magnetometers.
MuJoCo does not model complete FTS and IMUs natively, so we combine supported MJCF sensor constructs to map to a single ``ros2_control`` sensor.

Force-Torque Sensors
~~~~~~~~~~~~~~~~~~~~

Model ``force`` and ``torque`` sensors separately in the MJCF, suffixed with ``_force`` and ``_torque``.
Each optionally takes a ``noise`` attribute (standard deviation, in N / N*m) to add zero-mean Gaussian noise
to its readings, see :ref:`Sensor Noise <sensor_noise>` below:

.. code-block:: xml

   <sensor>
     <force name="fts_sensor_force" site="ft_frame" noise="0.0"/>
     <torque name="fts_sensor_torque" site="ft_frame" noise="0.0"/>
   </sensor>

Map them to a single ``ros2_control`` sensor:

.. code-block:: xml

   <sensor name="fts_sensor">
     <param name="mujoco_type">fts</param>
     <!-- mujoco_sensor_name does not need to match the ros2_control sensor name -->
     <param name="mujoco_sensor_name">fts_sensor</param>
     <!-- Defaults: _force and _torque -->
     <param name="force_mjcf_suffix">_force</param>
     <param name="torque_mjcf_suffix">_torque</param>
     <state_interface name="force.x"/>
     <state_interface name="force.y"/>
     <state_interface name="force.z"/>
     <state_interface name="torque.x"/>
     <state_interface name="torque.y"/>
     <state_interface name="torque.z"/>
   </sensor>

IMU
~~~

Simulate a ``framequat``, ``gyro``, and ``accelerometer`` as a single IMU. Each optionally takes a ``noise``
attribute (standard deviation) to add zero-mean Gaussian noise to its readings, see
:ref:`Sensor Noise <sensor_noise>` below:

.. code-block:: xml

   <sensor>
     <framequat name="imu_sensor_quat" objtype="site" objname="imu_sensor" noise="0.0"/>
     <gyro name="imu_sensor_gyro" site="imu_sensor" noise="0.0"/>
     <accelerometer name="imu_sensor_accel" site="imu_sensor" noise="0.0"/>
   </sensor>

Map to the corresponding ``ros2_control`` sensor:

.. code-block:: xml

   <sensor name="imu_sensor">
     <param name="mujoco_type">imu</param>
     <!-- mujoco_sensor_name does not need to match the ros2_control sensor name -->
     <param name="mujoco_sensor_name">imu_sensor</param>
     <!-- Defaults: _quat, _gyro, _accel -->
     <param name="orientation_mjcf_suffix">_quat</param>
     <param name="angular_velocity_mjcf_suffix">_gyro</param>
     <param name="linear_acceleration_mjcf_suffix">_accel</param>
     <state_interface name="orientation.x"/>
     <state_interface name="orientation.y"/>
     <state_interface name="orientation.z"/>
     <state_interface name="orientation.w"/>
     <state_interface name="angular_velocity.x"/>
     <state_interface name="angular_velocity.y"/>
     <state_interface name="angular_velocity.z"/>
     <state_interface name="linear_acceleration.x"/>
     <state_interface name="linear_acceleration.y"/>
     <state_interface name="linear_acceleration.z"/>
   </sensor>

These sensor state interfaces work out of the box with the standard ROS 2 broadcasters.

Magnetometer
~~~~~~~~~~~~

Model a MuJoCo ``magnetometer`` sensor in the MJCF. It optionally takes a ``noise`` attribute (standard
deviation) to add zero-mean Gaussian noise to its readings, see :ref:`Sensor Noise <sensor_noise>` below:

.. code-block:: xml

   <sensor>
     <magnetometer name="magnetometer_sensor" site="imu_sensor" noise="0.0"/>
   </sensor>

Map it to the corresponding ``ros2_control`` sensor:

.. code-block:: xml

   <sensor name="magnetometer_sensor">
     <param name="mujoco_type">magnetometer</param>
     <!-- mujoco_sensor_name does not need to match the ros2_control sensor name -->
     <param name="mujoco_sensor_name">magnetometer_sensor</param>
     <state_interface name="magnetic_field.x"/>
     <state_interface name="magnetic_field.y"/>
     <state_interface name="magnetic_field.z"/>
   </sensor>

.. _sensor_noise:

Sensor Noise
~~~~~~~~~~~~

Every MJCF sensor element used above (``force``, ``torque``, ``framequat``, ``gyro``, ``accelerometer``,
``framepos``, ``magnetometer``) accepts MuJoCo's native ``noise`` attribute: the standard deviation, in the
sensor's native units, of the noise added to its reading. It defaults to ``0`` (no noise). Noise magnitude is
entirely driven by the MJCF, e.g.:

.. code-block:: xml

   <sensor>
     <force name="fts_sensor_force" site="ft_frame" noise="0.5"/>
     <torque name="fts_sensor_torque" site="ft_frame" noise="0.05"/>
   </sensor>

.. note::

   MuJoCo compiles ``noise`` into ``mjModel::sensor_noise`` but does not apply it itself (``mj_step`` leaves
   ``sensordata`` noise-free) — it's normally left for tools like the ``simulate`` GUI to apply for display.
   This hardware interface applies it on every ``read()``, using its own RNG per ``ros2_control`` sensor
   (seeded from ``std::random_device``, so the noise sequence differs between runs; there is no seed
   parameter).

MJCF has no concept of noise *shape* though — ``noise`` only ever means "standard deviation of zero-mean
noise". Choose the shape with the ``ros2_control`` ``noise_distribution`` parameter, applying to every field
of that sensor:

.. code-block:: xml

   <sensor name="fts_sensor">
     <param name="mujoco_type">fts</param>
     <param name="mujoco_sensor_name">fts_sensor</param>
     <!-- "gaussian" (default) or "uniform" -->
     <param name="noise_distribution">gaussian</param>
     ...
   </sensor>

``uniform`` draws from ``[-stddev*sqrt(3), stddev*sqrt(3)]``, so its actual standard deviation still matches
the configured MJCF ``noise`` value — switching distributions doesn't change the noise magnitude, only its
shape (bounded vs. unbounded tails).

For an IMU, the configured ``noise`` values are also surfaced as the diagonal of that field's (previously
always-zero) covariance state interfaces (e.g. ``orientation_covariance.0``), for controllers that consume a
covariance estimate.

Sensor update rate
~~~~~~~~~~~~~~~~~~

By default every sensor (FTS, IMU, pose, magnetometer) is refreshed on every ``read()``, i.e. at the
controller manager rate. Set the ``ros2_control`` ``update_rate`` parameter (Hz) to emulate a slower sensor:
the state interfaces are then only refreshed once per ``1/update_rate`` seconds of simulation time, and hold
their last value (noise included) in between.

This exists because real sensors are often limited by their own sampling rate or communication bandwidth
(e.g. an IMU or force/torque sensor streaming over a slow bus). When the control loop runs faster than such
a sensor, the controller keeps seeing the same reading for several cycles. Setting ``update_rate`` to the
real sensor's rate reproduces this in simulation, so controllers are tested against stale data as they would
be on hardware.

.. code-block:: xml

   <sensor name="imu_sensor">
     <param name="mujoco_type">imu</param>
     <!-- Refreshed at 20 Hz: with a 200 Hz controller manager the value changes every 10 cycles -->
     <param name="update_rate">20</param>
     ...
   </sensor>

Rates that don't divide the controller manager rate keep their average frequency (e.g. 30 Hz at 200 Hz
alternates between 6 and 7 cycle holds). A missing, non-numeric or non-positive ``update_rate`` falls back to
the MJCF sensor's ``interval`` (see below), or to refreshing on every ``read()`` if that is unset too; invalid
values also log a warning.

**Relation to the MJCF** ``interval`` **attribute.** MuJoCo >= 3.12 lets an MJCF sensor declare its own
sampling period (``interval``, in seconds). When a ``ros2_control`` sensor has no ``update_rate``, the largest
``interval`` among its underlying MJCF sensors (e.g. an IMU's ``_quat``/``_gyro``/``_accel``) is used as its
refresh period, so the rate can be configured in either place:

.. code-block:: xml

   <!-- MJCF: refreshed every 0.05 s (20 Hz) without any ros2_control parameter -->
   <magnetometer name="magnetometer" site="imu_site" noise="0.01" interval="0.05"/>

An explicit ``update_rate`` takes precedence over ``interval``. ``update_rate`` is still needed on top of what
MuJoCo does with ``interval`` alone because:

- MuJoCo only holds a sensor's value between intervals if it also has a history buffer (``nsample`` > 0);
  ``interval`` on its own is silently ignored and the value changes on every step.
- MuJoCo never applies ``noise`` itself; this interface adds it on ``read()``. Only the ``update_rate`` gate
  holds the noisy value too, otherwise fresh noise would be drawn every control cycle.

What ``interval`` adds is skipping the sensor's computation between samples, and a value that is held
consistently for every consumer of ``mjData::sensordata`` (plugins, the simulate UI), not only for the
``ros2_control`` state interfaces. If ``nsample`` is set as well, MuJoCo samples on its own schedule, which
may be out of phase with this interface's, adding up to one period of extra latency.

.. warning::

   Cameras and lidar sensors are no longer supported in the base interface, they are now provided as ``mujoco_ros2_control_plugins``.
   Refer to the :ref:`CameraPlugin <camera_plugin>` and :ref:`RangefinderLidarPlugin <rangefinder_lidar_plugin>` for more information.

.. _simulation_topics_and_services:

Simulation Topics and Services
================================

Topics
------

``/mujoco_actuators_states`` (``sensor_msgs/msg/JointState``)
   Provides information on all internal MuJoCo joints, regardless of whether their interfaces are exposed via ``ros2_control``.

``/clock`` (``rosgraph_msgs/msg/Clock``)
   Contains the internal physics clock tracked by each MuJoCo simulation step. Its rate is limited while the physics and the
   control loop run in lockstep, see `Synchronization with the control loop`_.

Services
--------

``~/set_pause`` (``mujoco_ros2_control_msgs/srv/SetPause``)
   Pauses or resumes the simulation.

   - Set ``paused`` to ``true`` to pause, or ``false`` to resume.
   - Returns immediately with no blocking. Returns ``success = true`` even if already in the requested state.
   - When resuming, the physics loop automatically re-syncs its wall-clock reference so no catch-up steps are executed.

   .. code-block:: bash

      # Pause the simulation
      ros2 service call /ros2_control_node/set_pause mujoco_ros2_control_msgs/srv/SetPause "{paused: true}"

      # Resume the simulation
      ros2 service call /ros2_control_node/set_pause mujoco_ros2_control_msgs/srv/SetPause "{paused: false}"

``~/reset_world`` (``mujoco_ros2_control_msgs/srv/ResetWorld``)
   Resets the simulation state, optionally applying per-joint state overrides on top of the restored state.

   - If the optional ``keyframe`` string field is empty, the simulation is restored to the state captured at startup (initial joint positions, velocities, and control values).
   - If a ``keyframe`` name is provided, that named keyframe from the MJCF is applied instead.
   - ``state_overrides`` (``mujoco_ros2_control_msgs/SimulationState``): optional overrides applied on top of the
     restored state — ``joint_states`` for single-DOF (hinge/slide) joints keyed by MuJoCo joint name, and
     ``free_joints`` for free joints keyed by the name of the body each one drives.
     The split follows the representation: ``joint_states`` carries raw scalar joint coordinates, while
     ``free_joints`` carries a frame-relative Cartesian pose and twist. Ball and other multi-DOF joints fit
     neither and are not supported.
   - In ``joint_states``, ``position`` and ``velocity`` must each be empty or the same length as ``name``, so a given
     field is set for every listed joint or for none of them; an empty array leaves that field at its reset value.
     ``effort`` is not supported and must be empty.
   - In ``free_joints``, entries behave exactly like the ``~/set_free_joint_state`` service (see below), except that any
     ``pose``/``twist`` ``frame_id`` is resolved against body poses *after* the reset and *after* any ``joint_states``
     overrides have been written. An object can therefore be placed relative to where another body ends up, rather than
     where it was before the reset.
   - Returns ``success`` and a human-readable ``message``.

   .. note::

      There is no standalone service for setting a single-DOF joint; unlike free-joint bodies, articulated joints are
      usually actuated, so writing one has to re-sync the hardware interface's command interfaces and reset its PIDs.
      That reconciliation only happens as part of a reset, which is why the capability lives here.

   .. code-block:: bash

      # Reset to startup state
      ros2 service call /ros2_control_node/reset_world mujoco_ros2_control_msgs/srv/ResetWorld "{}"

      # Reset to a named MJCF keyframe
      ros2 service call /ros2_control_node/reset_world mujoco_ros2_control_msgs/srv/ResetWorld "{keyframe: 'home'}"

      # Reset to a keyframe, but with the cabinet door open and "box_1" placed on the table
      ros2 service call /ros2_control_node/reset_world mujoco_ros2_control_msgs/srv/ResetWorld \
        "{keyframe: 'home',
          state_overrides: {
            joint_states: {name: ['door_hinge'], position: [1.57]},
            free_joints: [
              {name: 'box_1', pose: {header: {frame_id: 'table'}, pose: {position: {z: 0.4}}}}
            ]
          }
        }"

   .. important::

      If controllers are active during the service call, the robot may reset to the initial state and then immediately
      snap back to its previous commanded position. Deactivate any active joint controllers before calling this service.
      This applies equally to ``state_overrides.joint_states`` targeting controlled joints: the hardware interface re-syncs
      its command interfaces to the overridden positions as part of the reset, but an active controller may still
      command the joints elsewhere on its next update.

``~/step_simulation`` (``mujoco_ros2_control_msgs/srv/StepSimulation``)
   Advances the paused simulation by an exact number of physics steps and blocks until all steps have completed.

   - ``steps`` (``uint32``): number of physics steps to execute. Must be ≥ 1.
   - Blocks until all requested steps finish, the simulation diverges, or a timeout is reached.
   - Returns ``success`` and a human-readable ``message``.
   - **The simulation must be paused** before calling this service. Returns ``success = false`` immediately if the simulation is running.
   - Timeout: whichever is larger — 30 s, or 10 ms × ``steps``.

   .. code-block:: bash

      # Step the simulation forward by 100 physics steps
      ros2 service call /ros2_control_node/step_simulation mujoco_ros2_control_msgs/srv/StepSimulation "{steps: 100}"

``~/set_free_joint_state`` (``mujoco_ros2_control_msgs/srv/SetFreeJointState``)
   Directly sets the pose and velocity of one or more MuJoCo free-joint objects (e.g. manipulable
   props) in a single call, each identified by the name of the body its free joint drives. Useful
   for teleporting or resetting object poses.

   - ``free_joints`` (``mujoco_ros2_control_msgs/FreeJointState[]``): list of free-joint
     bodies to set. Each entry has:

     - ``name`` (``string``): name of the MuJoCo body driven by the target free joint.
     - ``pose`` (``geometry_msgs/PoseStamped``): desired pose. An unset ``orientation``
       defaults to identity. ``pose.header.frame_id`` selects the reference frame: empty
       (default) means the world frame; set to the name of another MuJoCo body to compose
       ``pose.pose`` onto that body's current world pose, letting you place an object relative
       to a link instead of computing its world pose yourself. ``pose.header.stamp`` is not
       used.
     - ``twist`` (``geometry_msgs/TwistStamped``): desired velocity. Left at its default
       (all-zero), the object comes to rest at the new pose. ``twist.header.frame_id`` selects
       the reference frame the same way as ``pose.header.frame_id``, but **independently**: if
       set, ``twist.twist`` is rotated into the world frame using that body's current world
       orientation (the reference body's own velocity is not added). ``twist.header.stamp`` is
       not used.

   - ``pose`` and ``twist`` are resolved **independently** -- they may reference different
     bodies, or one may be world-frame while the other is relative.
   - Application is **atomic across the whole list**: every entry is validated (body exists, is
     driven by a free joint, and any ``pose``/``twist`` ``frame_id`` names a known body) before
     anything is written. Returns ``success = false`` (with no data modified for *any* entry) if
     a single entry is invalid; ``message`` identifies the offending entry by index and body
     name.
   - If the same body name appears more than once in the list, entries are applied in order, so
     the last one wins.
   - To *observe* the current state of every free-joint object, see the ``FreeJointPlugin`` in
     ``mujoco_ros2_control_plugins`` (published on its ``free_joint_states`` topic).

   .. code-block:: bash

      # Teleport "box_1" to (x=0, y=0, z=1) with identity orientation, at rest
      ros2 service call /ros2_control_node/set_free_joint_state \
        mujoco_ros2_control_msgs/srv/SetFreeJointState \
        "{free_joints: [{name: 'box_1', pose: {pose: {position: {x: 0.0, y: 0.0, z: 1.0}}}}]}"

      # Place "box_1" 10 cm above the "gripper_link" body, in that link's frame, while giving
      # it a world-frame velocity
      ros2 service call /ros2_control_node/set_free_joint_state \
        mujoco_ros2_control_msgs/srv/SetFreeJointState \
        "{free_joints: [{name: 'box_1',
                         pose: {header: {frame_id: 'gripper_link'}, pose: {position: {z: 0.1}}},
                         twist: {twist: {linear: {x: 0.2}}}}]}"

      # Teleport both "box_1" and "box_2" in a single, atomic call
      ros2 service call /ros2_control_node/set_free_joint_state \
        mujoco_ros2_control_msgs/srv/SetFreeJointState \
        "{free_joints: [
          {name: 'box_1', pose: {pose: {position: {x: 0.0, y: 0.0, z: 1.0}}}},
          {name: 'box_2', pose: {pose: {position: {x: 1.0, y: 0.0, z: 1.0}}}}
        ]}"

Debugging
=========

The simulator provides several mechanisms for pausing execution and advancing it in a controlled, step-by-step fashion.
This is useful for inspecting robot state, verifying controller output, or reproducing intermittent issues.

Pausing the Simulation
----------------------

Click the **Pause** button in the MuJoCo Simulate window (or press **Space**) to pause the physics loop.
When paused, the simulation clock stops advancing and no physics steps are executed until explicitly requested.

Single-Stepping via the Keyboard
---------------------------------

While the simulation window is focused and the simulation is **paused**, press the **right arrow key** (``→``) to
advance the simulation by exactly one physics step.
Holding the key down advances the simulation continuously one step at a time, allowing slow frame-by-frame inspection.

The status overlay in the top-right corner of the simulation window shows the current state (``Running`` / ``Paused``)
and the total number of physics steps executed.

Single-Stepping via ROS 2 Service
-----------------------------------

The ``~/step_simulation`` service allows programmatic step-by-step control from the command line or from test/debug scripts.
This is particularly useful for automated testing scenarios where a reproducible sequence of physics steps is needed.

.. code-block:: bash

   # Pause the simulation first (from the UI or via the set_pause service), then:

   # Advance by a single physics step
   ros2 service call /ros2_control_node/step_simulation mujoco_ros2_control_msgs/srv/StepSimulation "{steps: 1}"

   # Advance by 500 steps (blocks until complete)
   ros2 service call /ros2_control_node/step_simulation mujoco_ros2_control_msgs/srv/StepSimulation "{steps: 500}"

The service call blocks until all requested steps have been executed, the simulation diverges, or a timeout is reached.
This makes it safe to pipeline service calls sequentially without additional synchronisation (send a command → step N times → read state → repeat).

.. note::

   ``~/step_simulation`` requires the simulation to be **paused**. Calling it while the simulation is running
   returns ``success: false`` immediately without executing any steps.
