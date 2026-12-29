// Copyright (C) 2026 ros2_control Development Team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//         http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Authors: Julia Jia

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>

#include <hardware_interface/version.h>
#include <mujoco/mujoco.h>
#include <hardware_interface/hardware_info.hpp>
#include <mujoco_ros2_control/mujoco_system_interface.hpp>
#include <mujoco_ros2_control/sim_display_text.hpp>
#include <rclcpp/rclcpp.hpp>

#define ROS_DISTRO_HUMBLE (HARDWARE_INTERFACE_VERSION_MAJOR < 3)

class HeadlessInitTest : public ::testing::Test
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
    // Create a simple MuJoCo model
    create_test_model();

    // Initialize hardware interface
    hardware_info_ = create_hardware_info();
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

    // Clean up test file
    if (std::filesystem::exists(test_model_path_))
    {
      std::filesystem::remove(test_model_path_);
    }
  }

  void create_test_model()
  {
    // Create a simple MuJoCo XML with two bodies and a floor
    test_model_path_ = "/tmp/test_headless_init_model.xml";
    std::ofstream file(test_model_path_);
    file << R"(<?xml version="1.0"?>
<mujoco model="test_headless_init">
  <option timestep="0.002"/>

  <size nconmax="100"/>

  <worldbody>
    <!-- Floor as infinite plane directly in worldbody (static by default) -->
    <geom name="floor_geom" type="plane" size="0 0 1"
          contype="1" conaffinity="1"/>

    <body name="box1" pos="0 0 0.1">
      <freejoint name="box1_joint"/>
      <inertial pos="0 0 0" mass="1.0" diaginertia="0.01 0.01 0.01"/>
      <geom name="box1_geom" type="box" size="0.05 0.05 0.05"
            contype="1" conaffinity="1" friction="0.6"/>
    </body>

    <body name="box2" pos="0.2 0 0.1">
      <freejoint/>
      <inertial pos="0 0 0" mass="1.0" diaginertia="0.01 0.01 0.01"/>
      <geom name="box2_geom" type="box" size="0.05 0.05 0.05"
            contype="1" conaffinity="1" friction="0.6"/>
      <site name="site1"/>
    </body>
  </worldbody>

  <actuator>
    <velocity name="actuator1" site="site1"/>
  </actuator>
</mujoco>
)";
    file.close();
  }

  hardware_interface::HardwareInfo create_hardware_info()
  {
    hardware_interface::HardwareInfo info;
    info.name = "test_mujoco";
    info.type = "system";
    info.hardware_parameters["mujoco_model"] = test_model_path_;
    info.hardware_parameters["meshdir"] = "";
    info.hardware_parameters["headless"] = "true";           // Enable headless mode for CI compatibility
    info.hardware_parameters["disable_rendering"] = "true";  // Disable cameras/lidar to avoid OpenGL issues in tests

    return info;
  }

  std::string test_model_path_;
  hardware_interface::HardwareInfo hardware_info_;
  std::shared_ptr<mujoco_ros2_control::MujocoSystemInterface> interface_;

  hardware_interface::CallbackReturn initialize_interface()
  {
#if ROS_DISTRO_HUMBLE
    return interface_->on_init(hardware_info_);
#else
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = hardware_info_;
    return interface_->on_init(params);
#endif
  }

  double sim_time()
  {
    mjData* data = nullptr;
    interface_->get_data(data);
    const double value = data->time;
    mj_deleteData(data);
    return value;
  }
};

TEST_F(HeadlessInitTest, HeadlessInitialization)
{
  // Test that MujocoSystemInterface can be initialized in headless mode
#if ROS_DISTRO_HUMBLE
  auto result = interface_->on_init(hardware_info_);
#else
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info = hardware_info_;
  auto result = interface_->on_init(params);
#endif
  ASSERT_EQ(result, hardware_interface::CallbackReturn::SUCCESS);

  // Check that the data and model are available, meaning initializing was successful.
  auto start = std::chrono::steady_clock::now();
  auto timeout = std::chrono::seconds(1);
  mjModel* test_model = nullptr;
  mjData* test_data = nullptr;
  while (std::chrono::steady_clock::now() - start < timeout)
  {
    interface_->get_model(test_model);
    interface_->get_data(test_data);
    if (test_model != nullptr && test_data != nullptr)
    {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  ASSERT_NE(test_model, nullptr) << "Model failed to initialize within timeout";
  ASSERT_NE(test_data, nullptr) << "Model failed to initialize within timeout";

  // Test that we can export state interfaces without crashing
#if ROS_DISTRO_HUMBLE
  auto state_interfaces = interface_->export_state_interfaces();
#else
  auto state_interfaces = interface_->on_export_state_interfaces();
#endif
  EXPECT_GE(state_interfaces.size(), 0);
}

// Verify that on_activate() returns SUCCESS and does not start an OpenGL rendering thread when
// the model has no <camera> elements. Without the fix, glfwInit()/gladLoadGL would be called
// unconditionally and could crash on headless hosts that have GLFW but no usable GL driver.
TEST_F(HeadlessInitTest, HeadlessActivateWithoutCameras)
{
  hardware_interface::HardwareInfo info;
  info.name = "test_mujoco_no_cameras";
  info.type = "system";
  info.hardware_parameters["mujoco_model"] = test_model_path_;
  info.hardware_parameters["meshdir"] = "";
  info.hardware_parameters["headless"] = "true";
  // Intentionally omit "disable_rendering" — the fix must not rely on that workaround.

#if ROS_DISTRO_HUMBLE
  auto init_result = interface_->on_init(info);
#else
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info = info;
  auto init_result = interface_->on_init(params);
#endif
  ASSERT_EQ(init_result, hardware_interface::CallbackReturn::SUCCESS);

  // Wait for model and data to be available.
  auto start = std::chrono::steady_clock::now();
  auto timeout = std::chrono::seconds(1);
  mjModel* test_model = nullptr;
  mjData* test_data = nullptr;
  while (std::chrono::steady_clock::now() - start < timeout)
  {
    interface_->get_model(test_model);
    interface_->get_data(test_data);
    if (test_model != nullptr && test_data != nullptr)
    {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  ASSERT_NE(test_model, nullptr) << "Model failed to initialize within timeout";
  ASSERT_NE(test_data, nullptr) << "Data failed to initialize within timeout";

  // ncam == 0 for the test model; on_activate must not launch a GLFW/OpenGL thread.
  rclcpp_lifecycle::State active_state(0, "active");
  auto activate_result = interface_->on_activate(active_state);
  EXPECT_EQ(activate_result, hardware_interface::CallbackReturn::SUCCESS);
}

TEST_F(HeadlessInitTest, SpeedFactorParamInitialization)
{
  hardware_info_.hardware_parameters["sim_speed_factor"] = "0.5";

#if ROS_DISTRO_HUMBLE
  auto result = interface_->on_init(hardware_info_);
#else
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info = hardware_info_;
  auto result = interface_->on_init(params);
#endif
  ASSERT_EQ(result, hardware_interface::CallbackReturn::SUCCESS);

  // Wait for the model to load so the physics thread starts.
  auto start = std::chrono::steady_clock::now();
  mjModel* test_model = nullptr;
  mjData* test_data = nullptr;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(2))
  {
    interface_->get_model(test_model);
    interface_->get_data(test_data);
    if (test_model != nullptr && test_data != nullptr)
    {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  ASSERT_NE(test_model, nullptr) << "Model failed to initialize within timeout";
  ASSERT_NE(test_data, nullptr) << "Data failed to initialize within timeout";

  // Let the physics thread run a few steps to confirm sim_speed_factor does not
  // cause a crash and the sim advances time.
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  // Re-snapshot data after physics has had time to run (get_data copies the current state).
  interface_->get_data(test_data);

  // sim_time should have advanced from zero
  EXPECT_GT(test_data->time, 0.0) << "Simulation time did not advance with sim_speed_factor=0.5";
}

#if !ROS_DISTRO_HUMBLE
// After write(), the physics must stop at the end of the control period and wait for the next command.
TEST_F(HeadlessInitTest, PhysicsWaitsForWrite)
{
  hardware_info_.rw_rate = 100;  // 5 steps of 2 ms
  ASSERT_EQ(initialize_interface(), hardware_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time time(0, 0, RCL_ROS_TIME);
  const rclcpp::Duration period(std::chrono::milliseconds(10));
  const auto run_cycle = [&]() {
    interface_->read(time, period);
    interface_->write(time, period);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    return sim_time();
  };
  double previous = run_cycle();  // Catches a running simulation
  for (int i = 0; i < 4; ++i)
  {
    const double current = run_cycle();
    EXPECT_NEAR(current - previous, 0.01, 1e-9) << "in cycle " << i;
    previous = current;
  }
}

// The sim time, and with it the clock behind the period, can go back when a saved state is loaded.
TEST_F(HeadlessInitTest, PidAcceptsNegativePeriod)
{
  const std::string gains_path = "/tmp/test_headless_init_pid.yaml";
  std::ofstream(gains_path) << "/**:\n  ros__parameters:\n    pid_gains.velocity.hinge: {p: 2.0, i: 0.0, d: 0.0}\n";
  std::ofstream(test_model_path_)
      << R"(<mujoco><worldbody><body><joint name="hinge"/><geom size="0.1"/></body></worldbody>
<actuator><motor name="motor" joint="hinge"/></actuator></mujoco>)";
  hardware_info_.hardware_parameters["pids_config_file"] = gains_path;
  hardware_interface::ComponentInfo joint;
  joint.name = "hinge";
  joint.type = "joint";
  joint.command_interfaces.resize(1);
  joint.command_interfaces[0].name = "velocity";
  joint.state_interfaces = joint.command_interfaces;
  hardware_info_.joints.push_back(joint);
  ASSERT_EQ(initialize_interface(), hardware_interface::CallbackReturn::SUCCESS);
  std::filesystem::remove(gains_path);
  const auto commands = interface_->on_export_command_interfaces();
  ASSERT_EQ(interface_->perform_command_mode_switch({ "hinge/velocity" }, {}), hardware_interface::return_type::OK);

  const rclcpp::Time time(0, 0, RCL_ROS_TIME);
  interface_->read(time, rclcpp::Duration(0, 0));
  EXPECT_NO_THROW(interface_->write(time, rclcpp::Duration(std::chrono::milliseconds(-1))));
}

TEST_F(HeadlessInitTest, ControlTimeoutCanBeDisabled)
{
  hardware_info_.rw_rate = 100;
  hardware_info_.hardware_parameters["control_timeout"] = "0";
  ASSERT_EQ(initialize_interface(), hardware_interface::CallbackReturn::SUCCESS);

  const rclcpp::Duration period(std::chrono::milliseconds(10));
  interface_->read(rclcpp::Time(0, 0, RCL_ROS_TIME), period);
  interface_->write(rclcpp::Time(0, 0, RCL_ROS_TIME), period);
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
  const double before = sim_time();
  std::this_thread::sleep_for(std::chrono::milliseconds(200));  // Twice the default timeout
  EXPECT_EQ(sim_time(), before);
}

TEST_F(HeadlessInitTest, SyncWithControlCanBeDisabled)
{
  hardware_info_.rw_rate = 100;
  hardware_info_.hardware_parameters["sync_with_control"] = "false";
  ASSERT_EQ(initialize_interface(), hardware_interface::CallbackReturn::SUCCESS);

  const rclcpp::Duration period(std::chrono::milliseconds(10));
  interface_->read(rclcpp::Time(0, 0, RCL_ROS_TIME), period);
  interface_->write(rclcpp::Time(0, 0, RCL_ROS_TIME), period);
  const double before = sim_time();
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  EXPECT_GT(sim_time() - before, 0.02);
}
#endif

// ROS parameters (e.g. from --ros-args -p or a params file) must take precedence over the
// URDF <hardware><param> values, so users don't have to edit the URDF to change them.
TEST_F(HeadlessInitTest, RosParameterOverridesUrdfParameter)
{
  // The URDF points at a non-existent model; only the ROS override makes init succeed.
  hardware_info_.hardware_parameters["mujoco_model"] = "/nonexistent/model.xml";

  // Global ROS args are read at rclcpp::init, so restart the context with the override.
  rclcpp::shutdown();
  const std::string override_arg = "mujoco_model:=" + test_model_path_;
  const char* argv[] = { "test", "--ros-args", "-p", override_arg.c_str() };
  rclcpp::init(4, argv);

#if ROS_DISTRO_HUMBLE
  auto result = interface_->on_init(hardware_info_);
#else
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info = hardware_info_;
  auto result = interface_->on_init(params);
#endif
  EXPECT_EQ(result, hardware_interface::CallbackReturn::SUCCESS);

  rclcpp_lifecycle::State inactive_state(0, "inactive");
  interface_->on_deactivate(inactive_state);
  interface_.reset();

  // Restore the default context for the remaining tests / teardown.
  rclcpp::shutdown();
  rclcpp::init(0, nullptr);
}

// camera_tracked_body can be set as a ROS parameter on the simulator node, without touching the URDF.
TEST_F(HeadlessInitTest, CameraTrackedBodyFromRosParameter)
{
  rclcpp::shutdown();
  const char* argv[] = { "test", "--ros-args", "-p", "camera_tracked_body:=box2" };
  rclcpp::init(4, argv);

#if ROS_DISTRO_HUMBLE
  ASSERT_EQ(interface_->on_init(hardware_info_), hardware_interface::CallbackReturn::SUCCESS);
#else
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info = hardware_info_;
  ASSERT_EQ(interface_->on_init(params), hardware_interface::CallbackReturn::SUCCESS);
#endif

  mjModel* model = nullptr;
  interface_->get_model(model);
  ASSERT_NE(model, nullptr);
  const int box2_id = mj_name2id(model, mjOBJ_BODY, "box2");
  mj_deleteModel(model);
  ASSERT_NE(box2_id, -1);

  // The camera is set once the physics thread has loaded the model.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (interface_->get_camera().trackbodyid != box2_id && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(interface_->get_camera().type, mjCAMERA_TRACKING);
  EXPECT_EQ(interface_->get_camera().trackbodyid, box2_id);

  rclcpp_lifecycle::State inactive_state(0, "inactive");
  interface_->on_deactivate(inactive_state);
  interface_.reset();

  rclcpp::shutdown();
  rclcpp::init(0, nullptr);
}

TEST(SimDisplayTextTest, ComposesAllRowsWhenRunning)
{
  const auto [title, content] = mujoco_ros2_control::compose_sim_display_text(
      /*running=*/true, /*step_count=*/1234, /*sim_time=*/2.5,
      /*desired_pct=*/50.0, /*actual_pct=*/48.3, /*ncon=*/7);

  EXPECT_EQ(title, "Status\nSteps\nSim Time\nDesired Speed\nActual Speed\nContacts");
  EXPECT_EQ(content, "Running\n1234\n2.500 s\n50.0%\n48.3%\n7");

  // Title and content must line up row-for-row, otherwise the overlay is misaligned.
  const auto count_rows = [](const std::string& s) { return std::count(s.begin(), s.end(), '\n'); };
  EXPECT_EQ(count_rows(title), count_rows(content));
}

TEST(SimDisplayTextTest, ReportsPausedStatus)
{
  const auto [title, content] = mujoco_ros2_control::compose_sim_display_text(
      /*running=*/false, /*step_count=*/0, /*sim_time=*/0.0,
      /*desired_pct=*/100.0, /*actual_pct=*/0.0, /*ncon=*/0);

  EXPECT_EQ(content, "Paused\n0\n0.000 s\n100.0%\n0.0%\n0");
}

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  return result;
}
