cmake_minimum_required(VERSION 3.16)

project(mujoco_ros2_control_tests)

find_package(ros2_control_cmake REQUIRED)
set_compiler_options()
if(APPLE)
  # size_t is unsigned long here too, but clang also flags the int conversions GCC lets pass.
  add_compile_options(-Wno-error=sign-conversion)
endif()
export_windows_symbols()

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(hardware_interface REQUIRED)
  find_package(pluginlib REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(transmission_interface REQUIRED)
  find_package(mujoco_ros2_control REQUIRED)
  find_package(mujoco_ros2_control_msgs REQUIRED)
  find_package(mujoco_ros2_control_plugins REQUIRED)

  # Compile a test plugin alongside base plugins to make sure it works.
  add_library(test_plugin SHARED src/test_plugin.cpp)
  target_link_libraries(test_plugin
    ${mujoco_ros2_control_plugins_TARGETS}
    pluginlib::pluginlib
    ${std_msgs_TARGETS}
  )

  install(TARGETS test_plugin
    LIBRARY DESTINATION lib
  )

  pluginlib_export_plugin_description_file(
    mujoco_ros2_control_plugins src/test_plugin.xml
  )

  # A transmission with a read_only actuator, which no transmission of transmission_interface supports.
  add_library(relative_transmission SHARED src/relative_transmission.cpp)
  target_link_libraries(relative_transmission
    hardware_interface::hardware_interface
    pluginlib::pluginlib
    transmission_interface::transmission_interface
  )

  install(TARGETS relative_transmission
    LIBRARY DESTINATION lib
  )

  pluginlib_export_plugin_description_file(
    transmission_interface src/relative_transmission.xml
  )

  # End-to-end check that reset_world and read() dispatch on_reset()/update_read()/update_write() to loaded plugins.
  ament_add_gtest(test_world_reset_dispatch test/test_world_reset_dispatch.cpp)
  target_link_libraries(test_world_reset_dispatch
    ${mujoco_ros2_control_TARGETS}
    ${mujoco_ros2_control_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    rclcpp::rclcpp
    hardware_interface::hardware_interface
  )

  install(
    DIRECTORY launch config test_resources
    DESTINATION share/${PROJECT_NAME}
  )

  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  # Run each launch test with a unique ROS_DOMAIN_ID so concurrent or
  # tearing-down test runs cannot cross-talk over DDS.
  function(add_ros_isolated_launch_test path)
    set(RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
    add_launch_test("${path}" RUNNER "${RUNNER}" ${ARGN})
  endfunction()

  add_ros_isolated_launch_test(test/robot_launch_test.py
    TIMEOUT 75
  )

  add_ros_isolated_launch_test(test/robot_launch_pid_test.py
    TIMEOUT 75
  )

  add_ros_isolated_launch_test(test/robot_launch_mjcf_generation_test.py
    TIMEOUT 250
  )

  add_ros_isolated_launch_test(test/robot_launch_mjcf_generation_from_robot_description_test.py
    TIMEOUT 250
  )

  add_ros_isolated_launch_test(test/robot_launch_transmission_test.py
    TIMEOUT 75
  )

  add_ros_isolated_launch_test(test/robot_launch_transmission_pid_test.py
    TIMEOUT 75
  )

  add_ros_isolated_launch_test(test/site_velocity_launch_test.py
    TIMEOUT 75
  )

  add_ros_isolated_launch_test(test/direct_match_transmission_launch_test.py
    TIMEOUT 75
  )

  # ActuatorInfo::read_only is not available on Humble
  if(hardware_interface_VERSION VERSION_GREATER_EQUAL 3)
    add_ros_isolated_launch_test(test/read_only_actuator_launch_test.py
      TIMEOUT 75
    )
  endif()
endif()

ament_package()
