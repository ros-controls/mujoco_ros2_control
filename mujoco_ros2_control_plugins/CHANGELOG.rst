^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mujoco_ros2_control_plugins
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.5 (2026-12-08)
------------------
* Return inf for 2D lidar no-return values and set scan timing (`#342 <https://github.com/pal-robotics-forks/mujoco_ros2_control/issues/342>`_)
* [FtsGravCompPlugin] Add zero ft sensor service in plugin (`#349 <https://github.com/pal-robotics-forks/mujoco_ros2_control/issues/349>`_)
* Contributors: Nathan Dunkelberger, Prajwal Dutta

0.1.4 (2026-10-29)
------------------
* Add update_read/update_write plugin hooks and fix FTS gravity compensation (`#328 <https://github.com/ros-controls/mujoco_ros2_control/issues/328>`_)
* Fix typo in plugins on_reset() docs (`#325 <https://github.com/ros-controls/mujoco_ros2_control/issues/325>`_)
* Contributors: Sai Kishor Kothakota, Sebastian Castro

0.1.3 (2026-10-08)
------------------
* Require frame_id to identify sensors in FTS grav comp pluggin (`#315 <https://github.com/pal-robotics-forks/mujoco_ros2_control/issues/315>`_)
* Add FTS Gravity Compensation Plugin (`#308 <https://github.com/pal-robotics-forks/mujoco_ros2_control/issues/308>`_)
* Contributors: Nathan Dunkelberger, Vedant Randive, Erik Holum, Sebastian Castro, Sai Kishor Kothakota

0.1.2 (2026-09-07)
------------------
* Add world_reset plugin hook and restore eq_active on world reset (`#294 <https://github.com/ros-controls/mujoco_ros2_control/issues/294>`_)
* Fix plugin parameter namespaces (`#291 <https://github.com/ros-controls/mujoco_ros2_control/issues/291>`_)
* Contributors: Bilal Gill, Sebastian Castro, Erik Holum

0.1.1 (2026-08-25)
------------------
* Fix the generate changelog of 0.1.0 (`#288 <https://github.com/pal-robotics-forks/mujoco_ros2_control/issues/288>`_)
* Contributors: Sai Kishor Kothakota

0.1.0 (2026-08-18)
------------------
* Add a pre-step callback to the simulation (`#282 <https://github.com/ros-controls/mujoco_ros2_control/issues/282>`_)
* Add base twist plugin for commanding the mobile base (`#254 <https://github.com/ros-controls/mujoco_ros2_control/issues/254>`_)
* [doc] Fix undefined label errors (`#260 <https://github.com/ros-controls/mujoco_ros2_control/issues/260>`_)
* Add missing documentation (`#249 <https://github.com/ros-controls/mujoco_ros2_control/issues/249>`_)
* Add missing dependencies (`#250 <https://github.com/ros-controls/mujoco_ros2_control/issues/250>`_)
* [CI] Fix dependency declarations for bloom (`#226 <https://github.com/ros-controls/mujoco_ros2_control/issues/226>`_)
* MuJoCo free joints state publisher plugin (`#247 <https://github.com/ros-controls/mujoco_ros2_control/issues/247>`_)
* Fix CameraPlugin default frame name to be consistent with docs.  (`#242 <https://github.com/ros-controls/mujoco_ros2_control/issues/242>`_)
* Make CI tests more robust (`#239 <https://github.com/ros-controls/mujoco_ros2_control/issues/239>`_)
* Fix links in interface docs, use auto label generator like the upstream (`#238 <https://github.com/ros-controls/mujoco_ros2_control/issues/238>`_)
* Add Plugin for the 3D Lidar Extension (`#207 <https://github.com/ros-controls/mujoco_ros2_control/issues/207>`_)
* Fix plugin export so that downstream plugins don't fail (`#215 <https://github.com/ros-controls/mujoco_ros2_control/issues/215>`_)
* Support polling, streaming, and disabled cameras in camera plugin (`#217 <https://github.com/ros-controls/mujoco_ros2_control/issues/217>`_)
* Refactor Rangefinder base Lidar as a Plugin (`#214 <https://github.com/ros-controls/mujoco_ros2_control/issues/214>`_)
* Refactor RGB-D Cameras to a Plugin (`#211 <https://github.com/ros-controls/mujoco_ros2_control/issues/211>`_)
* Migrate documentation to rst format for control.ros.org (`#188 <https://github.com/ros-controls/mujoco_ros2_control/issues/188>`_)
* Contributors: Christian Rauch, Erik Holum, Nathan Dunkelberger, Sai Kishor Kothakota, Sebastian Castro, msavchen-nasa, pang-yann

0.0.3 (2026-05-01)
------------------
* Add macro check using realtime_tools_MAJOR_VERSION (`#181 <https://github.com/ros-controls/mujoco_ros2_control/issues/181>`_)
* Add more useful plugins for the mujoco_ros2_control (`#165 <https://github.com/ros-controls/mujoco_ros2_control/issues/165>`_)
* Contributors: Sai Kishor Kothakota, Erik Holum

0.0.2 (2026-03-17)
------------------
* [Feature] MuJoCo ros2 control plugins (`#133 <https://github.com/ros-controls/mujoco_ros2_control/issues/133>`_)
* Contributors: Sai Kishor Kothakota, Erik Holum

0.0.1 (2026-02-24)
------------------
