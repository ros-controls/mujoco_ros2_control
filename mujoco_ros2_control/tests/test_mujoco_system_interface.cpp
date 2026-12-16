/**
 * Copyright (c) 2026, United States Government, as represented by the
 * Administrator of the National Aeronautics and Space Administration.
 *
 * All rights reserved.
 *
 * This software is licensed under the Apache License, Version 2.0
 * (the "License"); you may not use this file except in compliance with the
 * License. You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the
 * License for the specific language governing permissions and limitations
 * under the License.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <numeric>
#include <random>
#include <thread>

#include <hardware_interface/version.h>
#include <mujoco/mujoco.h>
#include <hardware_interface/hardware_info.hpp>
#include <rclcpp/rclcpp.hpp>

#include <mujoco_ros2_control/mujoco_system_interface.hpp>
#include <mujoco_ros2_control/utils.hpp>

#define ROS_DISTRO_HUMBLE (HARDWARE_INTERFACE_VERSION_MAJOR < 3)

namespace
{

// Pendulum model with framepos/framequat and magnetometer sensors on a site at the pendulum body origin.
constexpr const char* kTestModel = R"(<?xml version="1.0"?>
<mujoco model="test_system_interface">
  <option timestep="0.002" magnetic="0.1 0.2 0.3"/>

  <worldbody>
    <body name="pendulum" pos="0 0 1">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.02" fromto="0 0 0 0.3 0 0" mass="1"/>
      <site name="pendulum_site"/>
    </body>
  </worldbody>

  <sensor>
    <framepos name="pose_sensor_pos" objtype="site" objname="pendulum_site"/>
    <framequat name="pose_sensor_quat" objtype="site" objname="pendulum_site"/>
    <magnetometer name="magnetometer_sensor" site="pendulum_site"/>
    <magnetometer name="magnetometer_sensor_noisy" site="pendulum_site" noise="0.05"/>
  </sensor>
</mujoco>
)";

constexpr const char* kIntVelocityTestModel = R"(<?xml version="1.0"?>
<mujoco model="intvelocity_system_interface">
  <option timestep="0.002"/>

  <worldbody>
    <body name="wheel" pos="0 0 0">
      <joint name="wheel_joint" type="hinge" axis="0 1 0"/>
      <geom type="cylinder" size="0.1 0.02" mass="1"/>
    </body>
  </worldbody>

  <actuator>
    <intvelocity name="wheel_joint" joint="wheel_joint" kp="10" kv="1" ctrlrange="-5 5"
                 actrange="-100 100"/>
  </actuator>
</mujoco>
)";

// Ensure actuators driven by a plugin are loadable and controllable
constexpr const char* kPluginActuatorTestModel = R"(<?xml version="1.0"?>
<mujoco model="plugin_actuator_system_interface">
  <option timestep="0.002"/>

  <extension>
    <plugin plugin="mujoco_ros2_control.test_actuator">
      <instance name="test_actuator_instance"/>
    </plugin>
  </extension>

  <worldbody>
    <body name="arm" pos="0 0 0">
      <joint name="plugin_joint" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.02" fromto="0 0 0 0.3 0 0" mass="1"/>
    </body>
  </worldbody>

  <actuator>
    <plugin name="plugin_joint" joint="plugin_joint" plugin="mujoco_ros2_control.test_actuator"
            instance="test_actuator_instance" actdim="0"/>
  </actuator>
</mujoco>
)";

// Motor actuator with position and velocity PIDs. Gravity is disabled and the joint is heavily damped, such that
// the joint barely moves and the sign of the PID output is determined by the sign of the command.
constexpr const char* kMotorTestModel = R"(<?xml version="1.0"?>
<mujoco model="motor_system_interface">
  <option timestep="0.002" gravity="0 0 0"/>

  <worldbody>
    <body name="arm" pos="0 0 0">
      <joint name="motor_joint" type="hinge" axis="0 1 0" damping="10"/>
      <geom type="capsule" size="0.02" fromto="0 0 0 0.3 0 0" mass="1"/>
    </body>
  </worldbody>

  <actuator>
    <motor name="motor_joint" joint="motor_joint" ctrllimited="true" ctrlrange="-1 1"/>
  </actuator>
</mujoco>
)";

constexpr const char* kMotorPidConfig = R"(/**:
  ros__parameters:
    pid_gains:
      position:
        motor_joint:
          p: 10.0
          i: 0.0
          d: 0.0
          i_clamp_max: 1.0
          i_clamp_min: -1.0
      velocity:
        motor_joint:
          p: 10.0
          i: 0.0
          d: 0.0
          i_clamp_max: 1.0
          i_clamp_min: -1.0
)";

// Registers a no-op actuator plugin with MuJoCo so models can reference it.
//
// Safe to call from every test: the registration happens once per process (the function-local static), because
// MuJoCo's plugin registry is process-global and never reset between tests. Registering the same name again would
// be rejected by mjp_registerPlugin and fail the EXPECT_TRUE below.
// If another test needs a different plugin, give it a different plugin name and its own registration helper rather
// than reusing this one, so the two cannot collide in the shared registry.
void register_test_actuator_plugin()
{
  static const bool registered = []() {
    mjpPlugin plugin;
    mjp_defaultPlugin(&plugin);
    plugin.name = "mujoco_ros2_control.test_actuator";
    plugin.capabilityflags |= mjPLUGIN_ACTUATOR;
    plugin.nstate = [](const mjModel*, int) { return 0; };
    plugin.init = [](const mjModel*, mjData*, int) { return 0; };
    plugin.reset = [](const mjModel*, mjtNum*, void*, int) {};
    plugin.compute = [](const mjModel*, mjData*, int, int) {};
    return mjp_registerPlugin(&plugin) >= 0;
  }();
  EXPECT_TRUE(registered);
}

// Write to disk for testing
const std::string kTestModelPath = "/tmp/test_mujoco_system_interface_model.xml";
const std::string kIntVelocityTestModelPath = "/tmp/test_mujoco_system_interface_intvelocity_model.xml";
const std::string kPluginActuatorTestModelPath = "/tmp/test_mujoco_system_interface_plugin_actuator_model.xml";
const std::string kMotorTestModelPath = "/tmp/test_mujoco_system_interface_motor_model.xml";
const std::string kMotorPidConfigPath = "/tmp/test_mujoco_system_interface_motor_pids.yaml";
void write_test_model()
{
  std::ofstream file(kTestModelPath);
  file << kTestModel;
  file.close();
}

void write_plugin_actuator_test_model()
{
  std::ofstream file(kPluginActuatorTestModelPath);
  file << kPluginActuatorTestModel;
  file.close();
}

void write_intvelocity_test_model()
{
  std::ofstream file(kIntVelocityTestModelPath);
  file << kIntVelocityTestModel;
  file.close();
}

void write_motor_test_model()
{
  std::ofstream model_file(kMotorTestModelPath);
  model_file << kMotorTestModel;
  model_file.close();
  std::ofstream pid_file(kMotorPidConfigPath);
  pid_file << kMotorPidConfig;
  pid_file.close();
}

// Builds a ros2_control magnetometer ComponentInfo mapped to `mujoco_sensor_name`, with the standard
// magnetic_field.{x,y,z} state interfaces. `extra_params` are merged in on top of the required ones
// (e.g. "noise_distribution").
hardware_interface::ComponentInfo
make_magnetometer_sensor(const std::string& name, const std::string& mujoco_sensor_name,
                         const std::unordered_map<std::string, std::string>& extra_params = {})
{
  hardware_interface::ComponentInfo sensor_info;
  sensor_info.name = name;
  sensor_info.parameters[mujoco_ros2_control::MUJOCO_TYPE_PARAM] = mujoco_ros2_control::MUJOCO_TYPE_MAGNETOMETER;
  sensor_info.parameters[mujoco_ros2_control::MUJOCO_SENSOR_NAME_PARAM] = mujoco_sensor_name;
  for (const auto& [key, value] : extra_params)
  {
    sensor_info.parameters[key] = value;
  }
  for (const auto* interface_name : { "magnetic_field.x", "magnetic_field.y", "magnetic_field.z" })
  {
    hardware_interface::InterfaceInfo interface_info;
    interface_info.name = interface_name;
    sensor_info.state_interfaces.push_back(interface_info);
  }
  return sensor_info;
}

struct NoiseStats
{
  double mean;
  double stddev;
};

// Computes the sample mean and (population) standard deviation of `samples`.
NoiseStats compute_stats(const std::vector<double>& samples)
{
  const double count = static_cast<double>(samples.size());
  const double mean = std::accumulate(samples.begin(), samples.end(), 0.0) / count;
  double variance = 0.0;
  for (const double sample : samples)
  {
    variance += (sample - mean) * (sample - mean);
  }
  variance /= count;
  return { mean, std::sqrt(variance) };
}

}  // namespace

class MujocoSystemInterfaceTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok())
    {
      rclcpp::shutdown();
    }
  }

  void SetUp() override
  {
    write_test_model();
    interface_ = std::make_shared<mujoco_ros2_control::MujocoSystemInterface>();
  }

  void TearDown() override
  {
    // Deactivate interface before destroying to stop threads cleanly
    if (interface_)
    {
      rclcpp_lifecycle::State inactive_state(0, "inactive");
      interface_->on_deactivate(inactive_state);
      interface_.reset();
    }

    // Clean up test files if present
    if (std::filesystem::exists(kTestModelPath))
    {
      std::filesystem::remove(kTestModelPath);
    }
    if (std::filesystem::exists(kIntVelocityTestModelPath))
    {
      std::filesystem::remove(kIntVelocityTestModelPath);
    }
    for (const auto& path : { kPluginActuatorTestModelPath, kMotorTestModelPath, kMotorPidConfigPath })
    {
      if (std::filesystem::exists(path))
      {
        std::filesystem::remove(path);
      }
    }
  }

  // Create the hardware info to initialize the interface with, in headless mode.
  hardware_interface::HardwareInfo create_hardware_info()
  {
    hardware_interface::HardwareInfo info;
    info.name = "test_mujoco_system_interface";
    info.type = "system";
    info.hardware_parameters["mujoco_model"] = kTestModelPath;
    info.hardware_parameters["meshdir"] = "";
    info.hardware_parameters["headless"] = "true";
    info.hardware_parameters["disable_rendering"] = "true";
    return info;
  }

  // Initialize the interface with the given hardware info.
  hardware_interface::CallbackReturn initialize_interface(const hardware_interface::HardwareInfo& hardware_info)
  {
#if ROS_DISTRO_HUMBLE
    return interface_->on_init(hardware_info);
#else
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = hardware_info;
    return interface_->on_init(params);
#endif
  }

  // Exports state interfaces via whichever API this distro provides, as shared pointers
  // (std::shared_ptr, not StateInterface::SharedPtr: that typedef doesn't exist on Humble).
  std::vector<std::shared_ptr<hardware_interface::StateInterface>> export_state_interfaces()
  {
#if ROS_DISTRO_HUMBLE
    std::vector<std::shared_ptr<hardware_interface::StateInterface>> interfaces;
    for (auto& state_interface : interface_->export_state_interfaces())
    {
      interfaces.push_back(std::make_shared<hardware_interface::StateInterface>(std::move(state_interface)));
    }
    return interfaces;
#else
    std::vector<std::shared_ptr<hardware_interface::StateInterface>> interfaces;
    for (const auto& state_interface : interface_->on_export_state_interfaces())
    {
      interfaces.push_back(std::const_pointer_cast<hardware_interface::StateInterface>(state_interface));
    }
    return interfaces;
#endif
  }

  // Helper function to poll a condition until it returns true or the timeout expires.
  bool wait_until(std::function<bool()> condition, std::chrono::milliseconds timeout = std::chrono::seconds(5),
                  std::chrono::milliseconds poll_interval = std::chrono::milliseconds(10))
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline)
    {
      if (condition())
        return true;
      std::this_thread::sleep_for(poll_interval);
    }
    return condition();
  }

  // Reads a state interface's current value, abstracting the ROS-distro-specific accessor.
  static double get_value(const hardware_interface::StateInterface& state_interface)
  {
#if ROS_DISTRO_HUMBLE
    return state_interface.get_value();
#else
    return state_interface.get_optional().value();
#endif
  }

  std::shared_ptr<mujoco_ros2_control::MujocoSystemInterface> interface_;
};

TEST_F(MujocoSystemInterfaceTest, IntVelocityActuatorSupportsVelocityCommandInterface)
{
  write_intvelocity_test_model();
  auto hardware_info = create_hardware_info();
  hardware_info.hardware_parameters["mujoco_model"] = kIntVelocityTestModelPath;

  hardware_interface::ComponentInfo joint_info;
  joint_info.name = "wheel_joint";

  hardware_interface::InterfaceInfo command_interface;
  command_interface.name = hardware_interface::HW_IF_VELOCITY;
  joint_info.command_interfaces.push_back(command_interface);

  for (const auto* interface_name :
       { hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_EFFORT })
  {
    hardware_interface::InterfaceInfo state_interface;
    state_interface.name = interface_name;
    joint_info.state_interfaces.push_back(state_interface);
  }
  hardware_info.joints.push_back(joint_info);

  ASSERT_EQ(initialize_interface(hardware_info), hardware_interface::CallbackReturn::SUCCESS);

  mjModel* model = nullptr;
  interface_->get_model(model);
  ASSERT_NE(model, nullptr);
  const int actuator_id = mj_name2id(model, mjOBJ_ACTUATOR, "wheel_joint");
  ASSERT_NE(actuator_id, -1);
  EXPECT_EQ(model->actuator_dyntype[actuator_id], mjDYN_INTEGRATOR);

#if ROS_DISTRO_HUMBLE
  auto command_interfaces = interface_->export_command_interfaces();
  auto& exported_command_interface = command_interfaces.front();
#else
  auto command_interfaces = interface_->on_export_command_interfaces();
  auto& exported_command_interface = *command_interfaces.front();
#endif
  ASSERT_EQ(command_interfaces.size(), 1u);
  EXPECT_EQ(exported_command_interface.get_name(), "wheel_joint/velocity");

  constexpr double velocity_command = 2.0;
#if ROS_DISTRO_HUMBLE
  exported_command_interface.set_value(velocity_command);
#else
  ASSERT_TRUE(exported_command_interface.set_value(velocity_command));
#endif
  ASSERT_EQ(interface_->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002)),
            hardware_interface::return_type::OK);

  mjData* data = nullptr;
  ASSERT_TRUE(wait_until([&]() {
    interface_->get_data(data);
    return data != nullptr && std::abs(data->ctrl[actuator_id] - velocity_command) < 1e-9;
  })) << "Velocity command was not written to the intvelocity actuator ctrl input";

  mj_deleteData(data);
  mj_deleteModel(model);
}

// Releasing a velocity command interface must stop the actuator instead of keeping the last command, and claiming
// the interface again must resume writing the command.
TEST_F(MujocoSystemInterfaceTest, ReleasedVelocityCommandInterfaceStopsActuator)
{
  write_intvelocity_test_model();
  auto hardware_info = create_hardware_info();
  hardware_info.hardware_parameters["mujoco_model"] = kIntVelocityTestModelPath;

  hardware_interface::ComponentInfo joint_info;
  joint_info.name = "wheel_joint";

  hardware_interface::InterfaceInfo command_interface;
  command_interface.name = hardware_interface::HW_IF_VELOCITY;
  joint_info.command_interfaces.push_back(command_interface);

  for (const auto* interface_name :
       { hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_EFFORT })
  {
    hardware_interface::InterfaceInfo state_interface;
    state_interface.name = interface_name;
    joint_info.state_interfaces.push_back(state_interface);
  }
  hardware_info.joints.push_back(joint_info);

  ASSERT_EQ(initialize_interface(hardware_info), hardware_interface::CallbackReturn::SUCCESS);

  mjModel* model = nullptr;
  interface_->get_model(model);
  ASSERT_NE(model, nullptr);
  const int actuator_id = mj_name2id(model, mjOBJ_ACTUATOR, "wheel_joint");
  ASSERT_NE(actuator_id, -1);

#if ROS_DISTRO_HUMBLE
  auto command_interfaces = interface_->export_command_interfaces();
  ASSERT_EQ(command_interfaces.size(), 1u);
  auto& exported_command_interface = command_interfaces.front();
  auto set_command = [&](double value) { exported_command_interface.set_value(value); };
#else
  auto command_interfaces = interface_->on_export_command_interfaces();
  ASSERT_EQ(command_interfaces.size(), 1u);
  auto& exported_command_interface = *command_interfaces.front();
  auto set_command = [&](double value) { ASSERT_TRUE(exported_command_interface.set_value(value)); };
#endif

  // Run a read/write cycle, like the controller manager, and wait until the simulation applies the control.
  // The read is required, since write() starts from the control values read back from the simulation.
  auto write_and_expect_ctrl = [&](double expected_ctrl) {
    ASSERT_EQ(interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002)),
              hardware_interface::return_type::OK);
    ASSERT_EQ(interface_->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002)),
              hardware_interface::return_type::OK);
    EXPECT_TRUE(wait_until([&]() {
      mjData* data = nullptr;
      interface_->get_data(data);
      const bool applied = data != nullptr && std::abs(data->ctrl[actuator_id] - expected_ctrl) < 1e-9;
      mj_deleteData(data);
      return applied;
    })) << "Actuator ctrl did not reach "
        << expected_ctrl;
  };

  const std::vector<std::string> velocity_interface = { "wheel_joint/" +
                                                        std::string(hardware_interface::HW_IF_VELOCITY) };

  // The claimed velocity interface is written to the actuator.
  set_command(2.0);
  write_and_expect_ctrl(2.0);

  // After releasing the interface, the last command is no longer applied and the actuator is stopped.
  set_command(3.0);
  ASSERT_EQ(interface_->perform_command_mode_switch({}, velocity_interface), hardware_interface::return_type::OK);
  write_and_expect_ctrl(0.0);

  // Claiming the interface again resumes writing the command.
  ASSERT_EQ(interface_->perform_command_mode_switch(velocity_interface, {}), hardware_interface::return_type::OK);
  write_and_expect_ctrl(3.0);

  mj_deleteModel(model);
}

// Motor actuator with position, velocity and effort command interfaces, using the position and velocity PIDs.
// Checks what is applied to the actuator when command interfaces are released and claimed.
class MotorActuatorCommandModeSwitchTest : public MujocoSystemInterfaceTest
{
protected:
  void SetUp() override
  {
    MujocoSystemInterfaceTest::SetUp();
    write_motor_test_model();
    auto hardware_info = create_hardware_info();
    hardware_info.hardware_parameters["mujoco_model"] = kMotorTestModelPath;
    hardware_info.hardware_parameters["pids_config_file"] = kMotorPidConfigPath;

    hardware_interface::ComponentInfo joint_info;
    joint_info.name = "motor_joint";
    for (const auto* interface_name :
         { hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_EFFORT })
    {
      hardware_interface::InterfaceInfo interface_info;
      interface_info.name = interface_name;
      joint_info.command_interfaces.push_back(interface_info);
      joint_info.state_interfaces.push_back(interface_info);
    }
    hardware_info.joints.push_back(joint_info);

    ASSERT_EQ(initialize_interface(hardware_info), hardware_interface::CallbackReturn::SUCCESS);

    mjModel* model = nullptr;
    interface_->get_model(model);
    ASSERT_NE(model, nullptr);
    actuator_id_ = mj_name2id(model, mjOBJ_ACTUATOR, "motor_joint");
    mj_deleteModel(model);
    ASSERT_NE(actuator_id_, -1);

#if ROS_DISTRO_HUMBLE
    command_interfaces_ = interface_->export_command_interfaces();
#else
    command_interfaces_ = interface_->on_export_command_interfaces();
#endif
    ASSERT_EQ(command_interfaces_.size(), 3u);

    // Start without any claimed command interface
    ASSERT_EQ(interface_->perform_command_mode_switch({}, { name(hardware_interface::HW_IF_POSITION) }),
              hardware_interface::return_type::OK);
  }

  static std::string name(const std::string& interface_type)
  {
    return "motor_joint/" + interface_type;
  }

  void set_command(const std::string& interface_type, double value)
  {
    for (auto& command_interface : command_interfaces_)
    {
#if ROS_DISTRO_HUMBLE
      if (command_interface.get_name() == name(interface_type))
      {
        command_interface.set_value(value);
        return;
      }
#else
      if (command_interface->get_name() == name(interface_type))
      {
        ASSERT_TRUE(command_interface->set_value(value));
        return;
      }
#endif
    }
    FAIL() << "Command interface " << name(interface_type) << " not found";
  }

  void switch_mode(const std::vector<std::string>& start, const std::vector<std::string>& stop)
  {
    ASSERT_EQ(interface_->perform_command_mode_switch(start, stop), hardware_interface::return_type::OK);
  }

  // Run a read/write cycle, like the controller manager, and wait until the simulation applies a control that
  // satisfies the condition.
  void write_and_expect_ctrl(const std::function<bool(double)>& condition, const std::string& description)
  {
    ASSERT_EQ(interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002)),
              hardware_interface::return_type::OK);
    ASSERT_EQ(interface_->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002)),
              hardware_interface::return_type::OK);
    double ctrl = std::numeric_limits<double>::quiet_NaN();
    EXPECT_TRUE(wait_until([&]() {
      mjData* data = nullptr;
      interface_->get_data(data);
      if (data == nullptr)
      {
        return false;
      }
      ctrl = data->ctrl[actuator_id_];
      mj_deleteData(data);
      return condition(ctrl);
    })) << "Actuator ctrl "
        << ctrl << " is not " << description;
  }

  void write_and_expect_ctrl(double expected_ctrl)
  {
    write_and_expect_ctrl([expected_ctrl](double ctrl) { return std::abs(ctrl - expected_ctrl) < 1e-9; },
                          std::to_string(expected_ctrl));
  }

  static bool is_positive(double ctrl)
  {
    return ctrl > 0.5;
  }

  static bool is_negative(double ctrl)
  {
    return ctrl < -0.5;
  }

  int actuator_id_{ -1 };
#if ROS_DISTRO_HUMBLE
  std::vector<hardware_interface::CommandInterface> command_interfaces_;
#else
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_interfaces_;
#endif
};

// Releasing an effort command interface on a motor actuator removes the torque instead of keeping the last command.
TEST_F(MotorActuatorCommandModeSwitchTest, ReleasedEffortCommandInterfaceStopsActuator)
{
  switch_mode({ name(hardware_interface::HW_IF_EFFORT) }, {});
  set_command(hardware_interface::HW_IF_EFFORT, 0.5);
  write_and_expect_ctrl(0.5);

  set_command(hardware_interface::HW_IF_EFFORT, 0.75);
  switch_mode({}, { name(hardware_interface::HW_IF_EFFORT) });
  write_and_expect_ctrl(0.0);

  switch_mode({ name(hardware_interface::HW_IF_EFFORT) }, {});
  write_and_expect_ctrl(0.75);
}

// Releasing a velocity command interface that is tracked by a velocity PID stops the actuator.
TEST_F(MotorActuatorCommandModeSwitchTest, ReleasedVelocityPidCommandInterfaceStopsActuator)
{
  switch_mode({ name(hardware_interface::HW_IF_VELOCITY) }, {});
  set_command(hardware_interface::HW_IF_VELOCITY, 1.0);
  write_and_expect_ctrl(is_positive, "positive");

  switch_mode({}, { name(hardware_interface::HW_IF_VELOCITY) });
  write_and_expect_ctrl(0.0);

  set_command(hardware_interface::HW_IF_VELOCITY, -1.0);
  switch_mode({ name(hardware_interface::HW_IF_VELOCITY) }, {});
  write_and_expect_ctrl(is_negative, "negative");
}

// Releasing a position command interface that is tracked by a position PID keeps the PID running on the last setpoint,
// such that the joint holds its position. The setpoint written by the controller while it is deactivated is applied.
TEST_F(MotorActuatorCommandModeSwitchTest, ReleasedPositionPidCommandInterfaceHoldsPosition)
{
  switch_mode({ name(hardware_interface::HW_IF_POSITION) }, {});
  set_command(hardware_interface::HW_IF_POSITION, 1.0);
  write_and_expect_ctrl(is_positive, "positive");

  set_command(hardware_interface::HW_IF_POSITION, -1.0);
  switch_mode({}, { name(hardware_interface::HW_IF_POSITION) });
  write_and_expect_ctrl(is_negative, "negative");
}

// Switching directly from velocity to position in a single mode switch must apply the position PID, not stop the
// actuator.
TEST_F(MotorActuatorCommandModeSwitchTest, SwitchFromVelocityToPositionAppliesPositionCommand)
{
  switch_mode({ name(hardware_interface::HW_IF_VELOCITY) }, {});
  set_command(hardware_interface::HW_IF_VELOCITY, 1.0);
  write_and_expect_ctrl(is_positive, "positive");

  set_command(hardware_interface::HW_IF_POSITION, -1.0);
  switch_mode({ name(hardware_interface::HW_IF_POSITION) }, { name(hardware_interface::HW_IF_VELOCITY) });
  write_and_expect_ctrl(is_negative, "negative");
}

// Plugin actuators own their control loop, so the declared ros2_control command interface is written straight to ctrl,
// whatever interface is declared. Check all three, and that the actuator is accepted with each.
class PluginActuatorCommandInterfaceTest : public MujocoSystemInterfaceTest,
                                           public ::testing::WithParamInterface<const char*>
{
};

TEST_P(PluginActuatorCommandInterfaceTest, CommandIsWrittenDirectlyToCtrl)
{
  register_test_actuator_plugin();
  write_plugin_actuator_test_model();
  auto hardware_info = create_hardware_info();
  hardware_info.hardware_parameters["mujoco_model"] = kPluginActuatorTestModelPath;

  const std::string interface_name = GetParam();
  hardware_interface::ComponentInfo joint_info;
  joint_info.name = "plugin_joint";

  hardware_interface::InterfaceInfo command_interface;
  command_interface.name = interface_name;
  joint_info.command_interfaces.push_back(command_interface);

  for (const auto* state_name :
       { hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_EFFORT })
  {
    hardware_interface::InterfaceInfo state_interface;
    state_interface.name = state_name;
    joint_info.state_interfaces.push_back(state_interface);
  }
  hardware_info.joints.push_back(joint_info);

  ASSERT_EQ(initialize_interface(hardware_info), hardware_interface::CallbackReturn::SUCCESS);

  mjModel* model = nullptr;
  interface_->get_model(model);
  ASSERT_NE(model, nullptr);
  const int actuator_id = mj_name2id(model, mjOBJ_ACTUATOR, "plugin_joint");
  ASSERT_NE(actuator_id, -1);
  EXPECT_NE(model->actuator_plugin[actuator_id], -1);

#if ROS_DISTRO_HUMBLE
  auto command_interfaces = interface_->export_command_interfaces();
  auto& exported_command_interface = command_interfaces.front();
#else
  auto command_interfaces = interface_->on_export_command_interfaces();
  auto& exported_command_interface = *command_interfaces.front();
#endif
  ASSERT_EQ(command_interfaces.size(), 1u);
  EXPECT_EQ(exported_command_interface.get_name(), "plugin_joint/" + interface_name);

  constexpr double command = 0.75;
#if ROS_DISTRO_HUMBLE
  exported_command_interface.set_value(command);
#else
  ASSERT_TRUE(exported_command_interface.set_value(command));
#endif
  ASSERT_EQ(interface_->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002)),
            hardware_interface::return_type::OK);

  mjData* data = nullptr;
  ASSERT_TRUE(wait_until([&]() {
    interface_->get_data(data);
    return data != nullptr && std::abs(data->ctrl[actuator_id] - command) < 1e-9;
  })) << "Command was not written to the plugin actuator ctrl input";
  mj_deleteData(data);

  // Releasing the command interface leaves the ctrl input of a plugin actuator untouched, since only the plugin knows
  // how to interpret it.
  ASSERT_EQ(interface_->perform_command_mode_switch({}, { "plugin_joint/" + interface_name }),
            hardware_interface::return_type::OK);
  ASSERT_EQ(interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002)),
            hardware_interface::return_type::OK);
  ASSERT_EQ(interface_->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002)),
            hardware_interface::return_type::OK);
  // Give the simulation time to apply the control written above
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  mjData* released_data = nullptr;
  interface_->get_data(released_data);
  ASSERT_NE(released_data, nullptr);
  EXPECT_NEAR(released_data->ctrl[actuator_id], command, 1e-9)
      << "Releasing the command interface changed the plugin ctrl";

  mj_deleteData(released_data);
  mj_deleteModel(model);
}

INSTANTIATE_TEST_SUITE_P(Interfaces, PluginActuatorCommandInterfaceTest,
                         ::testing::Values(hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
                                           hardware_interface::HW_IF_EFFORT));

// A plugin actuator has a single ctrl input and cannot be told which command mode is active, so declaring more than one
// command interface on its joint is rejected at init rather than silently picking one.
TEST_F(MujocoSystemInterfaceTest, PluginActuatorWithMultipleCommandInterfacesFailsToInitialize)
{
  register_test_actuator_plugin();
  write_plugin_actuator_test_model();
  auto hardware_info = create_hardware_info();
  hardware_info.hardware_parameters["mujoco_model"] = kPluginActuatorTestModelPath;

  hardware_interface::ComponentInfo joint_info;
  joint_info.name = "plugin_joint";
  for (const auto* name : { hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY })
  {
    hardware_interface::InterfaceInfo command_interface;
    command_interface.name = name;
    joint_info.command_interfaces.push_back(command_interface);
  }
  hardware_interface::InterfaceInfo state_interface;
  state_interface.name = hardware_interface::HW_IF_POSITION;
  joint_info.state_interfaces.push_back(state_interface);
  hardware_info.joints.push_back(joint_info);

  EXPECT_THROW(initialize_interface(hardware_info), std::runtime_error);
}

// Pins the read()-side handle sync: without it, this would observe NaN instead of qpos/qvel.
TEST_F(MujocoSystemInterfaceTest, JointStateInterfacesReflectSimulationAfterRead)
{
  auto hardware_info = create_hardware_info();

  hardware_interface::ComponentInfo joint_info;
  joint_info.name = "hinge";
  for (const auto* interface_name : { hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY })
  {
    hardware_interface::InterfaceInfo state_interface;
    state_interface.name = interface_name;
    joint_info.state_interfaces.push_back(state_interface);
  }
  hardware_info.joints.push_back(joint_info);

  ASSERT_EQ(initialize_interface(hardware_info), hardware_interface::CallbackReturn::SUCCESS);

  // Wait for the pendulum to swing under gravity so qpos/qvel are non-zero.
  mjModel* model = nullptr;
  mjData* data = nullptr;
  ASSERT_TRUE(wait_until([&]() {
    interface_->get_model(model);
    interface_->get_data(data);
    return model != nullptr && data != nullptr && data->time > 0.1;
  })) << "Simulation did not start stepping";

  interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));

  const auto state_interfaces = export_state_interfaces();
  ASSERT_EQ(state_interfaces.size(), 2u);
  ASSERT_EQ(state_interfaces[0]->get_name(), "hinge/position");
  ASSERT_EQ(state_interfaces[1]->get_name(), "hinge/velocity");

#if ROS_DISTRO_HUMBLE
  const double position = state_interfaces[0]->get_value();
  const double velocity = state_interfaces[1]->get_value();
#else
  const double position = state_interfaces[0]->get_optional().value();
  const double velocity = state_interfaces[1]->get_optional().value();
#endif
  ASSERT_TRUE(std::isfinite(position)) << "Exported position state interface was not synced by read()";
  ASSERT_TRUE(std::isfinite(velocity)) << "Exported velocity state interface was not synced by read()";

  const int joint_id = mj_name2id(model, mjOBJ_JOINT, "hinge");
  ASSERT_NE(joint_id, -1);
  const double tol = 1e-9;
  EXPECT_NEAR(position, data->qpos[model->jnt_qposadr[joint_id]], tol);
  EXPECT_NEAR(velocity, data->qvel[model->jnt_dofadr[joint_id]], tol);

  mj_deleteData(data);
  mj_deleteModel(model);
}

TEST_F(MujocoSystemInterfaceTest, PoseSensorStateInterfacesRead)
{
  // Register a pose sensor mapped to the framepos/framequat sensors in the MJCF model.
  auto hardware_info = create_hardware_info();
  hardware_interface::ComponentInfo sensor_info;
  sensor_info.name = "pose_sensor";
  sensor_info.parameters[mujoco_ros2_control::MUJOCO_TYPE_PARAM] = mujoco_ros2_control::MUJOCO_TYPE_POSE;
  for (const auto* interface_name :
       { "position.x", "position.y", "position.z", "orientation.x", "orientation.y", "orientation.z", "orientation.w" })
  {
    hardware_interface::InterfaceInfo interface_info;
    interface_info.name = interface_name;
    sensor_info.state_interfaces.push_back(interface_info);
  }
  hardware_info.sensors.push_back(sensor_info);

  ASSERT_EQ(initialize_interface(hardware_info), hardware_interface::CallbackReturn::SUCCESS);

  // Wait for the model to load and for the physics loop to advance, so that the
  // simulation has computed and published sensor data at least once.
  mjModel* model = nullptr;
  mjData* data = nullptr;
  ASSERT_TRUE(wait_until([&]() {
    interface_->get_model(model);
    interface_->get_data(data);
    return model != nullptr && data != nullptr && data->time > 0.0;
  })) << "Simulation did not start stepping";

  // read() should pull the latest sensor values into the exported state interfaces.
  interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));

  // The pose sensor is the only component registered, so its interfaces are exported
  // in registration order: position.x/y/z, orientation.x/y/z/w.
  const auto state_interfaces = export_state_interfaces();
  ASSERT_EQ(state_interfaces.size(), 7u);
  ASSERT_EQ(state_interfaces[0]->get_name(), "pose_sensor/position.x");
  ASSERT_EQ(state_interfaces[1]->get_name(), "pose_sensor/position.y");
  ASSERT_EQ(state_interfaces[2]->get_name(), "pose_sensor/position.z");
  ASSERT_EQ(state_interfaces[3]->get_name(), "pose_sensor/orientation.x");
  ASSERT_EQ(state_interfaces[4]->get_name(), "pose_sensor/orientation.y");
  ASSERT_EQ(state_interfaces[5]->get_name(), "pose_sensor/orientation.z");
  ASSERT_EQ(state_interfaces[6]->get_name(), "pose_sensor/orientation.w");

#if ROS_DISTRO_HUMBLE
  const double position_z = state_interfaces[2]->get_value();
  const double qx = state_interfaces[3]->get_value();
  const double qy = state_interfaces[4]->get_value();
  const double qz = state_interfaces[5]->get_value();
  const double qw = state_interfaces[6]->get_value();
#else
  const double position_z = state_interfaces[2]->get_optional().value();
  const double qx = state_interfaces[3]->get_optional().value();
  const double qy = state_interfaces[4]->get_optional().value();
  const double qz = state_interfaces[5]->get_optional().value();
  const double qw = state_interfaces[6]->get_optional().value();
#endif

  // The site sits at the pendulum body origin at height 1.0, so the pose should be
  // a valid unit quaternion and a position fixed at the hinge point.
  const double tol = 1e-3;
  const double quat_norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
  EXPECT_NEAR(quat_norm, 1.0, tol);
  EXPECT_NEAR(position_z, 1.0, tol);
}

TEST_F(MujocoSystemInterfaceTest, MagnetometerSensorStateInterfacesRead)
{
  auto hardware_info = create_hardware_info();
  hardware_interface::ComponentInfo sensor_info;
  sensor_info.name = "magnetometer_sensor";
  sensor_info.parameters[mujoco_ros2_control::MUJOCO_TYPE_PARAM] = mujoco_ros2_control::MUJOCO_TYPE_MAGNETOMETER;
  for (const auto* interface_name : { "magnetic_field.x", "magnetic_field.y", "magnetic_field.z" })
  {
    hardware_interface::InterfaceInfo interface_info;
    interface_info.name = interface_name;
    sensor_info.state_interfaces.push_back(interface_info);
  }
  hardware_info.sensors.push_back(sensor_info);

  ASSERT_EQ(initialize_interface(hardware_info), hardware_interface::CallbackReturn::SUCCESS);

  mjModel* model = nullptr;
  mjData* data = nullptr;
  ASSERT_TRUE(wait_until([&]() {
    interface_->get_model(model);
    interface_->get_data(data);
    return model != nullptr && data != nullptr && data->time > 0.0;
  })) << "Simulation did not start stepping";

  interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));

  const auto state_interfaces = export_state_interfaces();
  ASSERT_EQ(state_interfaces.size(), 3u);
  ASSERT_EQ(state_interfaces[0]->get_name(), "magnetometer_sensor/magnetic_field.x");
  ASSERT_EQ(state_interfaces[1]->get_name(), "magnetometer_sensor/magnetic_field.y");
  ASSERT_EQ(state_interfaces[2]->get_name(), "magnetometer_sensor/magnetic_field.z");

  const int magnetometer_id = mj_name2id(model, mjOBJ_SENSOR, "magnetometer_sensor");
  ASSERT_NE(magnetometer_id, -1);
  const int magnetometer_data_index = model->sensor_adr[magnetometer_id];

#if ROS_DISTRO_HUMBLE
  const double magnetic_field_x = state_interfaces[0]->get_value();
  const double magnetic_field_y = state_interfaces[1]->get_value();
  const double magnetic_field_z = state_interfaces[2]->get_value();
#else
  const double magnetic_field_x = state_interfaces[0]->get_optional().value();
  const double magnetic_field_y = state_interfaces[1]->get_optional().value();
  const double magnetic_field_z = state_interfaces[2]->get_optional().value();
#endif

  const double tol = 1e-9;
  EXPECT_NEAR(magnetic_field_x, data->sensordata[magnetometer_data_index], tol);
  EXPECT_NEAR(magnetic_field_y, data->sensordata[magnetometer_data_index + 1], tol);
  EXPECT_NEAR(magnetic_field_z, data->sensordata[magnetometer_data_index + 2], tol);
}

TEST_F(MujocoSystemInterfaceTest, MagnetometerSensorNoiseIsApplied)
{
  // Register the underlying MJCF magnetometer twice: once via the plain sensor (no `noise` attribute) as a
  // noise-free baseline, and once via `magnetometer_sensor_noisy`, which sets noise="0.05" directly in the
  // MJCF (see kTestModel). Both are read from the exact same control_state_ snapshot within a single read()
  // call, so every reading's (noisy - raw) delta is a pure noise sample with no risk of racing a stepping sim.
  constexpr double kNoiseStdDev = 0.05;  // must match magnetometer_sensor_noisy's noise="0.05" in kTestModel
  auto hardware_info = create_hardware_info();
  hardware_info.sensors.push_back(make_magnetometer_sensor("magnetometer_sensor_raw", "magnetometer_sensor"));
  hardware_info.sensors.push_back(
      make_magnetometer_sensor("magnetometer_sensor_noisy_iface", "magnetometer_sensor_noisy"));

  ASSERT_EQ(initialize_interface(hardware_info), hardware_interface::CallbackReturn::SUCCESS);

  mjModel* model = nullptr;
  mjData* data = nullptr;
  ASSERT_TRUE(wait_until([&]() {
    interface_->get_model(model);
    interface_->get_data(data);
    return model != nullptr && data != nullptr && data->time > 0.0;
  })) << "Simulation did not start stepping";

  const auto state_interfaces = export_state_interfaces();
  ASSERT_EQ(state_interfaces.size(), 6u);

  constexpr int kSamples = 2000;
  std::vector<double> noise_samples;
  noise_samples.reserve(kSamples * 3);
  for (int i = 0; i < kSamples; ++i)
  {
    interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));
    for (int axis = 0; axis < 3; ++axis)
    {
      const double raw_value = get_value(*state_interfaces[axis]);
      const double noisy_value = get_value(*state_interfaces[3 + axis]);
      noise_samples.push_back(noisy_value - raw_value);
    }
  }

  const auto stats = compute_stats(noise_samples);

  // Generous bounds: tight enough to catch "noise not applied" (stddev ~ 0) or a badly mis-scaled
  // implementation, loose enough to avoid flaking on the randomness itself.
  EXPECT_NEAR(stats.mean, 0.0, 0.01);
  EXPECT_NEAR(stats.stddev, kNoiseStdDev, kNoiseStdDev * 0.2);
}

TEST_F(MujocoSystemInterfaceTest, MagnetometerSensorNoiseUsesIndependentRngPerSensor)
{
  // Two ros2_control sensors both mapped to the same noisy MJCF magnetometer (noise="0.05" in kTestModel,
  // see magnetometer_sensor_noisy). Each should draw from its own independently-seeded RNG, so their noise
  // sequences diverge even though the underlying clean signal (and configured noise stddev) is identical.
  auto hardware_info = create_hardware_info();
  hardware_info.sensors.push_back(make_magnetometer_sensor("magnetometer_sensor_a", "magnetometer_sensor_noisy"));
  hardware_info.sensors.push_back(make_magnetometer_sensor("magnetometer_sensor_b", "magnetometer_sensor_noisy"));

  ASSERT_EQ(initialize_interface(hardware_info), hardware_interface::CallbackReturn::SUCCESS);

  mjModel* model = nullptr;
  mjData* data = nullptr;
  ASSERT_TRUE(wait_until([&]() {
    interface_->get_model(model);
    interface_->get_data(data);
    return model != nullptr && data != nullptr && data->time > 0.0;
  })) << "Simulation did not start stepping";

  const auto state_interfaces = export_state_interfaces();
  ASSERT_EQ(state_interfaces.size(), 6u);

  bool saw_divergence = false;
  for (int i = 0; i < 20 && !saw_divergence; ++i)
  {
    interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));
    for (int axis = 0; axis < 3; ++axis)
    {
      if (std::abs(get_value(*state_interfaces[axis]) - get_value(*state_interfaces[3 + axis])) > 1e-9)
      {
        saw_divergence = true;
        break;
      }
    }
  }

  EXPECT_TRUE(saw_divergence) << "Two sensors mapped to the same noisy MJCF sensor should not share an RNG "
                                 "(their noise sequences should diverge)";
}

TEST_F(MujocoSystemInterfaceTest, MagnetometerSensorNoiseSupportsUniformDistribution)
{
  // magnetometer_sensor_noisy sets noise="0.05" in the MJCF; pairing it with a `noise_distribution=uniform`
  // ros2_control sensor here confirms the distribution choice is honored end-to-end (bounded samples with
  // stddev matching the MJCF value), not just in the add_sensor_noise() unit tests below.
  constexpr double kNoiseStdDev = 0.05;  // must match magnetometer_sensor_noisy's noise="0.05" in kTestModel
  const double bound = kNoiseStdDev * std::sqrt(3.0);
  auto hardware_info = create_hardware_info();
  hardware_info.sensors.push_back(make_magnetometer_sensor("magnetometer_sensor_raw", "magnetometer_sensor"));
  hardware_info.sensors.push_back(make_magnetometer_sensor("magnetometer_sensor_uniform", "magnetometer_sensor_noisy",
                                                           { { "noise_distribution", "uniform" } }));

  ASSERT_EQ(initialize_interface(hardware_info), hardware_interface::CallbackReturn::SUCCESS);

  mjModel* model = nullptr;
  mjData* data = nullptr;
  ASSERT_TRUE(wait_until([&]() {
    interface_->get_model(model);
    interface_->get_data(data);
    return model != nullptr && data != nullptr && data->time > 0.0;
  })) << "Simulation did not start stepping";

  const auto state_interfaces = export_state_interfaces();
  ASSERT_EQ(state_interfaces.size(), 6u);

  constexpr int kSamples = 2000;
  std::vector<double> noise_samples;
  noise_samples.reserve(kSamples * 3);
  for (int i = 0; i < kSamples; ++i)
  {
    interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));
    for (int axis = 0; axis < 3; ++axis)
    {
      const double raw_value = get_value(*state_interfaces[axis]);
      const double uniform_value = get_value(*state_interfaces[3 + axis]);
      const double sample = uniform_value - raw_value;
      ASSERT_LE(sample, bound + 1e-9) << "Uniform noise must never exceed its scaled bound";
      ASSERT_GE(sample, -bound - 1e-9) << "Uniform noise must never exceed its scaled bound";
      noise_samples.push_back(sample);
    }
  }

  const auto stats = compute_stats(noise_samples);

  // The uniform range is scaled by sqrt(3) so its true stddev should still match the configured MJCF value.
  EXPECT_NEAR(stats.mean, 0.0, 0.01);
  EXPECT_NEAR(stats.stddev, kNoiseStdDev, kNoiseStdDev * 0.2);
}

TEST_F(MujocoSystemInterfaceTest, SensorUpdateRateHoldsValueBetweenSamples)
{
  // Both sensors map to the noisy MJCF magnetometer, so every refresh yields a fresh value. The one without
  // `update_rate` must change on every read(); the 5 Hz one must hold its value until 0.2 s of sim time pass.
  auto hardware_info = create_hardware_info();
  hardware_info.sensors.push_back(make_magnetometer_sensor("magnetometer_every_read", "magnetometer_sensor_noisy"));
  hardware_info.sensors.push_back(
      make_magnetometer_sensor("magnetometer_5hz", "magnetometer_sensor_noisy", { { "update_rate", "5" } }));

  ASSERT_EQ(initialize_interface(hardware_info), hardware_interface::CallbackReturn::SUCCESS);

  mjModel* model = nullptr;
  mjData* data = nullptr;
  ASSERT_TRUE(wait_until([&]() {
    interface_->get_model(model);
    interface_->get_data(data);
    return model != nullptr && data != nullptr && data->time > 0.0;
  })) << "Simulation did not start stepping";

  const auto state_interfaces = export_state_interfaces();
  ASSERT_EQ(state_interfaces.size(), 6u);

  interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));
  const double every_read_first = get_value(*state_interfaces[0]);
  const double rate_limited_first = get_value(*state_interfaces[3]);
  const double first_sample_time = data->time;

  // Back-to-back reads land well within the 0.2 s period.
  for (int i = 0; i < 5; ++i)
  {
    interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));
    EXPECT_EQ(get_value(*state_interfaces[3]), rate_limited_first) << "Value must persist within the period";
  }
  EXPECT_NE(get_value(*state_interfaces[0]), every_read_first) << "Sensor without update_rate refreshes each read";

  // get_data() hands back a snapshot, so re-fetch it to observe sim time advancing.
  ASSERT_TRUE(wait_until([&]() {
    interface_->get_data(data);
    return data->time > first_sample_time + 0.25;
  }));
  interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));
  EXPECT_NE(get_value(*state_interfaces[3]), rate_limited_first) << "Value must refresh once the period elapsed";
}

TEST_F(MujocoSystemInterfaceTest, SensorUpdateRateDefaultsToMjcfInterval)
{
#if mjVERSION_HEADER < 3012000
  GTEST_SKIP() << "MJCF sensor interval requires MuJoCo >= 3.12.0";
#else
  // `interval` without `nsample` doesn't make MuJoCo hold the value, and MuJoCo never applies `noise`
  // itself, so a held value here proves the interface gated on the MJCF interval (noise included).
  const std::string model_path = "/tmp/test_mujoco_system_interface_interval_model.xml";
  {
    std::ofstream file(model_path);
    file << R"(<mujoco><option timestep="0.002" magnetic="0.1 0.2 0.3"/>
      <worldbody><body name="b" pos="0 0 1"><joint name="hinge" type="hinge" axis="0 1 0"/>
        <geom type="capsule" size="0.02" fromto="0 0 0 0.3 0 0" mass="1"/><site name="s"/></body></worldbody>
      <sensor><magnetometer name="magnetometer_interval" site="s" noise="0.05" interval="0.2"/></sensor>
    </mujoco>)";
  }
  auto hardware_info = create_hardware_info();
  hardware_info.hardware_parameters["mujoco_model"] = model_path;
  hardware_info.sensors.push_back(make_magnetometer_sensor("magnetometer_interval", "magnetometer_interval"));

  ASSERT_EQ(initialize_interface(hardware_info), hardware_interface::CallbackReturn::SUCCESS);
  std::filesystem::remove(model_path);

  mjData* data = nullptr;
  ASSERT_TRUE(wait_until([&]() {
    interface_->get_data(data);
    return data != nullptr && data->time > 0.0;
  })) << "Simulation did not start stepping";

  const auto state_interfaces = export_state_interfaces();
  ASSERT_EQ(state_interfaces.size(), 3u);

  interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));
  const double first_value = get_value(*state_interfaces[0]);
  const double first_sample_time = data->time;
  for (int i = 0; i < 5; ++i)
  {
    interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));
    EXPECT_EQ(get_value(*state_interfaces[0]), first_value) << "Value must persist within the MJCF interval";
  }

  ASSERT_TRUE(wait_until([&]() {
    interface_->get_data(data);
    return data->time > first_sample_time + 0.25;
  }));
  interface_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));
  EXPECT_NE(get_value(*state_interfaces[0]), first_value) << "Value must refresh once the MJCF interval elapsed";
#endif
}

TEST(GetNoiseDistributionTest, DefaultsToGaussianWhenParamAbsent)
{
  hardware_interface::ComponentInfo sensor;
  EXPECT_EQ(mujoco_ros2_control::get_noise_distribution(sensor), mujoco_ros2_control::NoiseDistribution::kGaussian);
}

TEST(GetNoiseDistributionTest, ReturnsUniformWhenParamSetToUniform)
{
  hardware_interface::ComponentInfo sensor;
  sensor.parameters["noise_distribution"] = "uniform";
  EXPECT_EQ(mujoco_ros2_control::get_noise_distribution(sensor), mujoco_ros2_control::NoiseDistribution::kUniform);
}

TEST(GetNoiseDistributionTest, ReturnsGaussianWhenParamExplicitlySetToGaussian)
{
  hardware_interface::ComponentInfo sensor;
  sensor.parameters["noise_distribution"] = "gaussian";
  EXPECT_EQ(mujoco_ros2_control::get_noise_distribution(sensor), mujoco_ros2_control::NoiseDistribution::kGaussian);
}

TEST(AddSensorNoiseTest, GaussianZeroStdDevIsNoOp)
{
  std::mt19937 rng(1);
  Eigen::Vector3d value(1.0, 2.0, 3.0);
  mujoco_ros2_control::add_sensor_noise(value, 0.0, mujoco_ros2_control::NoiseDistribution::kGaussian, rng);
  EXPECT_DOUBLE_EQ(value.x(), 1.0);
  EXPECT_DOUBLE_EQ(value.y(), 2.0);
  EXPECT_DOUBLE_EQ(value.z(), 3.0);
}

TEST(AddSensorNoiseTest, GaussianNonZeroStdDevChangesValue)
{
  std::mt19937 rng(1);
  Eigen::Vector3d value(1.0, 2.0, 3.0);
  mujoco_ros2_control::add_sensor_noise(value, 0.1, mujoco_ros2_control::NoiseDistribution::kGaussian, rng);
  EXPECT_NE(value.x(), 1.0);
  EXPECT_NE(value.y(), 2.0);
  EXPECT_NE(value.z(), 3.0);
}

TEST(AddSensorNoiseTest, GaussianSameSeedProducesSameNoise)
{
  std::mt19937 rng_a(7);
  std::mt19937 rng_b(7);
  Eigen::Vector3d value_a(0.0, 0.0, 0.0);
  Eigen::Vector3d value_b(0.0, 0.0, 0.0);
  mujoco_ros2_control::add_sensor_noise(value_a, 1.0, mujoco_ros2_control::NoiseDistribution::kGaussian, rng_a);
  mujoco_ros2_control::add_sensor_noise(value_b, 1.0, mujoco_ros2_control::NoiseDistribution::kGaussian, rng_b);
  EXPECT_TRUE(value_a.isApprox(value_b));
}

TEST(AddSensorNoiseTest, GaussianQuaternionRemainsNormalized)
{
  std::mt19937 rng(3);
  Eigen::Quaterniond value(1.0, 0.0, 0.0, 0.0);
  mujoco_ros2_control::add_sensor_noise(value, 0.2, mujoco_ros2_control::NoiseDistribution::kGaussian, rng);
  EXPECT_NEAR(value.norm(), 1.0, 1e-9);
}

// Steps a 200 Hz loop (accumulating time the way the physics loop does) and returns the cycle indices at
// which the gate allowed a refresh.
std::vector<int> due_cycles(mujoco_ros2_control::SensorUpdateRate& rate, int cycles, double start_time = 0.0)
{
  std::vector<int> due;
  double time = start_time;
  for (int i = 0; i < cycles; ++i, time += 0.005)
  {
    if (rate.is_update_due(time))
    {
      due.push_back(i);
    }
  }
  return due;
}

TEST(SensorUpdateRateTest, UnsetRateUpdatesEveryCycle)
{
  mujoco_ros2_control::SensorUpdateRate rate;
  EXPECT_EQ(due_cycles(rate, 25).size(), 25u);
}

TEST(SensorUpdateRateTest, TwentyHzAtTwoHundredHzUpdatesEveryTenCycles)
{
  mujoco_ros2_control::SensorUpdateRate rate{ 1.0 / 20.0 };
  EXPECT_EQ(due_cycles(rate, 41), (std::vector<int>{ 0, 10, 20, 30, 40 }));
}

TEST(SensorUpdateRateTest, NonDivisibleRateKeepsAverageFrequency)
{
  // 30 Hz does not divide 200 Hz; the gate must not round the period up to 7 cycles (28.6 Hz).
  mujoco_ros2_control::SensorUpdateRate rate{ 1.0 / 30.0 };
  EXPECT_EQ(due_cycles(rate, 200).size(), 30u);
}

TEST(GetSensorUpdatePeriodTest, ParsesRateAndFallsBackToEveryCycle)
{
  hardware_interface::ComponentInfo sensor;
  EXPECT_EQ(mujoco_ros2_control::get_sensor_update_period(sensor), 0.0);
  sensor.parameters["update_rate"] = "20";
  EXPECT_DOUBLE_EQ(mujoco_ros2_control::get_sensor_update_period(sensor), 0.05);
  for (const auto* invalid : { "0", "-5", "fast", "" })
  {
    sensor.parameters["update_rate"] = invalid;
    EXPECT_EQ(mujoco_ros2_control::get_sensor_update_period(sensor), 0.0) << "update_rate=" << invalid;
  }
}

TEST(GetSensorUpdatePeriodTest, FallsBackToMjcfIntervalWhenUpdateRateUnsetOrInvalid)
{
  hardware_interface::ComponentInfo sensor;
  EXPECT_DOUBLE_EQ(mujoco_ros2_control::get_sensor_update_period(sensor, 0.2), 0.2);
  sensor.parameters["update_rate"] = "fast";
  EXPECT_DOUBLE_EQ(mujoco_ros2_control::get_sensor_update_period(sensor, 0.2), 0.2);
  // An explicit update_rate takes precedence over the MJCF interval.
  sensor.parameters["update_rate"] = "20";
  EXPECT_DOUBLE_EQ(mujoco_ros2_control::get_sensor_update_period(sensor, 0.2), 0.05);
}

TEST(AddSensorNoiseTest, UniformZeroStdDevIsNoOp)
{
  std::mt19937 rng(1);
  Eigen::Vector3d value(1.0, 2.0, 3.0);
  mujoco_ros2_control::add_sensor_noise(value, 0.0, mujoco_ros2_control::NoiseDistribution::kUniform, rng);
  EXPECT_DOUBLE_EQ(value.x(), 1.0);
  EXPECT_DOUBLE_EQ(value.y(), 2.0);
  EXPECT_DOUBLE_EQ(value.z(), 3.0);
}

TEST(AddSensorNoiseTest, UniformQuaternionRemainsNormalized)
{
  std::mt19937 rng(3);
  Eigen::Quaterniond value(1.0, 0.0, 0.0, 0.0);
  mujoco_ros2_control::add_sensor_noise(value, 0.2, mujoco_ros2_control::NoiseDistribution::kUniform, rng);
  EXPECT_NEAR(value.norm(), 1.0, 1e-9);
}

TEST(AddSensorNoiseTest, UniformStaysWithinScaledBounds)
{
  // Uniform noise is drawn from [-stddev*sqrt(3), stddev*sqrt(3)] so its true stddev matches `stddev`,
  // unlike Gaussian noise, which has unbounded tails. This also distinguishes it from a mis-wired Gaussian.
  constexpr double kStdDev = 0.1;
  const double bound = kStdDev * std::sqrt(3.0);
  std::mt19937 rng(11);
  for (int i = 0; i < 5000; ++i)
  {
    Eigen::Vector3d value(0.0, 0.0, 0.0);
    mujoco_ros2_control::add_sensor_noise(value, kStdDev, mujoco_ros2_control::NoiseDistribution::kUniform, rng);
    ASSERT_LE(value.x(), bound);
    ASSERT_GE(value.x(), -bound);
    ASSERT_LE(value.y(), bound);
    ASSERT_GE(value.y(), -bound);
    ASSERT_LE(value.z(), bound);
    ASSERT_GE(value.z(), -bound);
  }
}

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  return result;
}
