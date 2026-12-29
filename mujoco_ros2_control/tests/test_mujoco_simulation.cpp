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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include <mujoco_ros2_control/mujoco_simulation.hpp>
#include <mujoco_ros2_control_msgs/msg/free_joint_state.hpp>
#include <mujoco_ros2_control_msgs/srv/reset_world.hpp>
#include <mujoco_ros2_control_msgs/srv/set_free_joint_state.hpp>

#include "render_loop_exit.hpp"

namespace
{

// Basic model for executing unit tests: a hinge joint with an actuator, plus two free-floating
// bodies ("free_object", "free_object_2") for exercising the free-joint state service, plus an
// inactive weld equality ("test_weld") for exercising the eq_active restore on world reset.
//    nu=1, nq=15 (1 hinge + 7 + 7 free joint), nv=13 (1 hinge + 6 + 6 free joint), nbody=4
//    (world + pendulum + free_object + free_object_2)
constexpr const char* kTestModel = R"(<?xml version="1.0"?>
<mujoco model="test_simulation">
  <option timestep="0.002"/>

  <worldbody>
    <body name="pendulum" pos="0 0 1">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.02" fromto="0 0 0 0.3 0 0" mass="1"/>
    </body>
    <body name="free_object" pos="1 0 1">
      <freejoint name="free_object_joint"/>
      <geom type="box" size="0.05 0.05 0.05" mass="1"/>
    </body>
    <body name="free_object_2" pos="2 0 1">
      <freejoint name="free_object_2_joint"/>
      <geom type="box" size="0.05 0.05 0.05" mass="1"/>
    </body>
  </worldbody>

  <actuator>
    <position name="hinge_pos" joint="hinge" kp="10"/>
  </actuator>

  <equality>
    <weld name="test_weld" body1="pendulum" body2="free_object" active="false"/>
  </equality>

  <keyframe>
    <key name="home" qpos="0.5 1 0 1 1 0 0 0 2 0 1 1 0 0 0"/>
  </keyframe>
</mujoco>
)";

// Write to disk for testing
const std::string kTestModelPath = "/tmp/test_mujoco_simulation_model.xml";
void write_test_model()
{
  std::ofstream file(kTestModelPath);
  file << kTestModel;
  file.close();
}

constexpr double TEST_TOLERANCE = 1e-9;
}  // namespace

TEST(SimTime, StepsAreExactlyOneTimestepApartInALongRun)
{
  const double timestep = 0.0005;
  double sim_time = 20000.0;
  int64_t previous = mujoco_ros2_control::sim_time_to_ros(sim_time).nanoseconds();
  int wrong_periods = 0;
  for (int i = 0; i < 2000000; ++i)
  {
    sim_time = mujoco_ros2_control::nearest_step_time(sim_time + timestep, timestep);
    const int64_t now = mujoco_ros2_control::sim_time_to_ros(sim_time).nanoseconds();
    wrong_periods += now - previous != 500000;
    previous = now;
  }
  EXPECT_EQ(wrong_periods, 0);
}

TEST(SimTime, KeepsATimeBetweenTwoSteps)
{
  EXPECT_EQ(mujoco_ros2_control::nearest_step_time(1.0007, 0.002), 1.0007);
  // Close to a step, but much further away than any rounding error
  EXPECT_EQ(mujoco_ros2_control::nearest_step_time(1.00001, 0.002), 1.00001);
}

TEST(SimTime, KeepsTheTimeWithoutATimestep)
{
  EXPECT_EQ(mujoco_ros2_control::nearest_step_time(1.5, 0.0), 1.5);
}

TEST(PhysicsLoopSleep, IsTwentyPercentOfTimestepCappedAtOneMillisecond)
{
  using mujoco_ros2_control::physics_loop_sleep_duration;
  using std::chrono::microseconds;
  EXPECT_EQ(physics_loop_sleep_duration(0.0005), microseconds(100));
  EXPECT_EQ(physics_loop_sleep_duration(0.002), microseconds(400));
  EXPECT_EQ(physics_loop_sleep_duration(0.005), microseconds(1000));
  EXPECT_EQ(physics_loop_sleep_duration(0.01), microseconds(1000));
}

TEST(PhysicsLoopSleep, WakesWhenTheNextStepIsDue)
{
  using mujoco_ros2_control::physics_loop_wake_time;
  using std::chrono::microseconds;
  const std::chrono::steady_clock::time_point now{ std::chrono::seconds(100) };
  EXPECT_EQ(physics_loop_wake_time(now, now + microseconds(300), 0.002), now + microseconds(300));
  // Capped so that pause, exit and speed changes are noticed quickly, also in slow motion
  EXPECT_EQ(physics_loop_wake_time(now, now + microseconds(5000), 0.002), now + microseconds(2000));
}

TEST(ControlGate, StaysOpenUntilTheFirstCommand)
{
  mujoco_ros2_control::ControlGate gate;
  gate.set_control_period(0.002);
  EXPECT_TRUE(gate.is_open(1000.0));
}

TEST(ControlGate, CoversOneControlPeriodFromTheStateOfTheCommand)
{
  mujoco_ros2_control::ControlGate gate;
  gate.set_control_period(0.002);
  gate.open_from(1.0);
  EXPECT_TRUE(gate.is_open(1.0));
  EXPECT_TRUE(gate.is_open(1.0015));
  EXPECT_FALSE(gate.is_open(1.002 - 1e-12)) << "accumulated rounding error must not allow an extra step";
  EXPECT_FALSE(gate.wait_until_open(1.002, std::chrono::milliseconds(1)));
  gate.open_from(1.002);
  EXPECT_TRUE(gate.wait_until_open(1.002, std::chrono::milliseconds(1)));
}

TEST(ControlGate, ReleaseOpensItUntilTheNextCommand)
{
  mujoco_ros2_control::ControlGate gate;
  gate.set_control_period(0.002);
  gate.open_from(1.0);
  gate.release();
  EXPECT_TRUE(gate.is_open(5.0));
  gate.open_from(5.0);
  EXPECT_FALSE(gate.is_open(5.002));
}

TEST(ControlGate, WithoutAControlPeriodItNeverCloses)
{
  mujoco_ros2_control::ControlGate gate;
  gate.open_from(1.0);
  EXPECT_TRUE(gate.is_open(5.0));
}

TEST(RenderLoopExitHandler, RequestsSimulationExitAndShutsOwningContext)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  std::atomic<int> exit_request{ 1 };
  std::atomic<bool> explicit_shutdown_requested{ false };

  ASSERT_TRUE(rclcpp::ok(context));
  EXPECT_TRUE(mujoco_ros2_control::detail::handle_render_loop_exit(exit_request, explicit_shutdown_requested, context));

  EXPECT_EQ(exit_request.load(), 1);
  EXPECT_FALSE(rclcpp::ok(context));
}

TEST(RenderLoopExitHandler, PreservesContextAfterExplicitShutdown)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  std::atomic<int> exit_request{ 1 };
  std::atomic<bool> explicit_shutdown_requested{ true };

  ASSERT_TRUE(rclcpp::ok(context));
  EXPECT_FALSE(mujoco_ros2_control::detail::handle_render_loop_exit(exit_request, explicit_shutdown_requested, context));

  EXPECT_EQ(exit_request.load(), 1);
  EXPECT_TRUE(rclcpp::ok(context));
  context->shutdown("test cleanup");
}

class MujocoSimulationTest : public ::testing::Test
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
    const auto* test_info = ::testing::UnitTest::GetInstance()->current_test_info();
    std::string node_name = std::string("test_sim_") + test_info->name();
    std::replace(node_name.begin(), node_name.end(), '/', '_');  // Separates the index of a parameterized test
    node_ = std::make_shared<rclcpp::Node>(node_name);
    executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>();
    executor_->add_node(node_);
    spin_thread_ = std::thread([this]() { executor_->spin(); });

    sim_ = std::make_unique<mujoco_ros2_control::MujocoSimulation>();
  }

  void TearDown() override
  {
    // Clean up the executor to kill callbacks
    if (executor_)
    {
      executor_->cancel();
    }
    if (spin_thread_.joinable())
    {
      spin_thread_.join();
    }
    // Clean up clients safely now that executor worker threads are joined
    clients_.clear();

    // Then tear down the sim
    if (sim_)
    {
      sim_->shutdown();
      sim_.reset();
    }
    node_.reset();
    executor_.reset();

    // Clean up test files if present
    if (std::filesystem::exists(kTestModelPath))
    {
      std::filesystem::remove(kTestModelPath);
    }
  }

  // Create a service client and track its lifetime so that it is not destroyed while
  // MultiThreadedExecutor is spinning, preventing race conditions and SIGSEGV in rmw_wait.
  template <typename ServiceT, typename... Args>
  typename rclcpp::Client<ServiceT>::SharedPtr create_client(Args&&... args)
  {
    auto client = node_->create_client<ServiceT>(std::forward<Args>(args)...);
    clients_.push_back(client);
    return client;
  }

  // initialize the simulation in headless mode with default settings.
  bool initialize_sim(const std::string& camera_tracked_body = "", double speed_factor = -1.0)
  {
    return sim_->initialize(node_, kTestModelPath, "/mujoco_robot_description", speed_factor, true, camera_tracked_body);
  }

  // Create a node that uses simulation time, let the simulation update its clock and wait for a command before every
  // step. The node has to be kept alive.
  rclcpp::Node::SharedPtr attach_control_node()
  {
    auto control_node = std::make_shared<rclcpp::Node>(
        "control", rclcpp::NodeOptions().parameter_overrides({ rclcpp::Parameter("use_sim_time", true) }));
    sim_->sync_with_control(sim_->model()->opt.timestep, 0.1, control_node->get_clock());
    return control_node;
  }

  // Answer every state with a command, like a control loop, as long as the condition holds.
  void run_control_loop_while(const std::function<bool()>& condition)
  {
    mujoco_ros2_control::MujocoSimulation::ControlState state;
    while (condition())
    {
      sim_->copy_control_state(state);
      sim_->control_step_done(state.time);
      std::this_thread::yield();
    }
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

  // Helper function to confirm physics loop has stopped by verifying the time has "settled".
  // Verifies that the sim is continuing to step, but the time remains constant for 10 iterations.
  bool wait_for_pause()
  {
    uint64_t prev = sim_->step_count();
    int settled_count = 0;
    return wait_until([&]() {
      uint64_t now = sim_->step_count();
      if (now == prev)
      {
        settled_count++;
      }
      else
      {
        settled_count = 0;
      }
      prev = now;
      return settled_count >= 10;
    });
  };

  // Pause or resume through the set_pause service. The first call must come from the test thread.
  // Clients are created lazily, after the sim has created its services: on Humble a client created
  // before its server can pass wait_for_service yet never receive the response.
  bool set_paused(bool paused)
  {
    if (!pause_client_)
    {
      pause_client_ = create_client<mujoco_ros2_control_msgs::srv::SetPause>(service_namespace() + "/set_pause");
      if (!pause_client_->wait_for_service(std::chrono::seconds(5)))
      {
        return false;
      }
    }
    auto req = std::make_shared<mujoco_ros2_control_msgs::srv::SetPause::Request>();
    req->paused = paused;
    auto future = pause_client_->async_send_request(req);
    return future.wait_for(std::chrono::seconds(5)) == std::future_status::ready && future.get()->success;
  }

  // Request steps through the step_simulation service without waiting for the result.
  auto request_steps(uint32_t steps)
  {
    if (!step_client_)
    {
      step_client_ =
          create_client<mujoco_ros2_control_msgs::srv::StepSimulation>(service_namespace() + "/step_simulation");
      EXPECT_TRUE(step_client_->wait_for_service(std::chrono::seconds(5))) << "step_simulation service not found";
    }
    auto req = std::make_shared<mujoco_ros2_control_msgs::srv::StepSimulation::Request>();
    req->steps = steps;
    return step_client_->async_send_request(req);
  }

  // Start the physics thread and leave the simulation paused once it is stepping.
  bool start_paused()
  {
    sim_->start_physics_thread();
    return wait_until([this]() { return sim_->data()->time > 0.0; }) && set_paused(true) && wait_for_pause();
  }

  std::string service_namespace() const
  {
    return std::string(node_->get_fully_qualified_name());
  }

  rclcpp::Client<mujoco_ros2_control_msgs::srv::SetPause>::SharedPtr pause_client_;
  rclcpp::Client<mujoco_ros2_control_msgs::srv::StepSimulation>::SharedPtr step_client_;

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::unique_ptr<mujoco_ros2_control::MujocoSimulation> sim_;
  std::vector<rclcpp::ClientBase::SharedPtr> clients_;
};

TEST_F(MujocoSimulationTest, TestInitialization)
{
  ASSERT_TRUE(initialize_sim());
  EXPECT_NE(sim_->model(), nullptr);
  EXPECT_NE(sim_->data(), nullptr);

  // nq/nv account for the "hinge" joint (1 each) plus the "free_object" and "free_object_2"
  // free joints (7 qpos each: xyz + wxyz quat; 6 qvel each: linear + angular).
  EXPECT_EQ(sim_->model()->nq, 15);
  EXPECT_EQ(sim_->model()->nv, 13);
  EXPECT_EQ(sim_->model()->nu, 1);
  EXPECT_EQ(sim_->model()->nbody, 4);
}

TEST_F(MujocoSimulationTest, TrackingCameraFollowsNamedBody)
{
  ASSERT_TRUE(initialize_sim("pendulum"));
  sim_->start_physics_thread();
  const int expected_id = mj_name2id(sim_->model(), mjOBJ_BODY, "pendulum");
  ASSERT_NE(expected_id, -1);
  EXPECT_TRUE(wait_until([this, expected_id]() {
    return sim_->camera().type == mjCAMERA_TRACKING && sim_->camera().trackbodyid == expected_id;
  })) << "Camera did not switch to tracking the requested body";
}

TEST_F(MujocoSimulationTest, TrackingCameraFallsBackOnUnknownBody)
{
  ASSERT_TRUE(initialize_sim("not_a_body"));

  sim_->start_physics_thread();

  // Let the physics loop run so that the camera would have been applied if it were going to be.
  ASSERT_TRUE(wait_until([this]() { return sim_->step_count() > 0; }));
  EXPECT_EQ(sim_->camera().type, mjCAMERA_FREE);
}

TEST_F(MujocoSimulationTest, ControlUpdateTests)
{
  ASSERT_TRUE(initialize_sim());

  // Simulate the read/write cycle in the ros2_control loop, making sure data
  // is updated where expected
  mjData* control = nullptr;
  sim_->copy_physics_data(control);
  ASSERT_NE(control, nullptr);

  // Update control inputs
  control->ctrl[0] = 0.75;
  control->qfrc_applied[0] = 1.5;

  // Apply to sim. Inputs are staged and copied into the sim data by the physics loop
  // immediately before each step, so they must not appear until stepping occurs.
  sim_->apply_control_data(control);
  EXPECT_DOUBLE_EQ(sim_->data()->ctrl[0], 0.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qfrc_applied[0], 0.0);

  // Once the physics loop starts stepping, the staged inputs should land in the sim data
  sim_->start_physics_thread();
  EXPECT_TRUE(wait_until([this]() { return sim_->data()->ctrl[0] == 0.75 && sim_->data()->qfrc_applied[0] == 1.5; }))
      << "Staged control inputs were not applied by the physics loop";

  mj_deleteData(control);
}

TEST_F(MujocoSimulationTest, PreStepCallbackAppliesXfrcApplied)
{
  ASSERT_TRUE(initialize_sim());

  // xfrc_applied is not staged through apply_control_data, instead we register a pre-step callback that
  // writes directly into the live mjData immediately before every mj_step.
  const size_t body_id = 1;
  sim_->set_pre_step_callback([body_id](mjData* data) {
    data->xfrc_applied[body_id * 6 + 0] = 1.0;
    data->xfrc_applied[body_id * 6 + 1] = 2.0;
    data->xfrc_applied[body_id * 6 + 2] = 3.0;
  });

  // The callback has not run yet as it is only invoked from the physics loop.
  EXPECT_DOUBLE_EQ(sim_->data()->xfrc_applied[body_id * 6 + 0], 0.0);

  sim_->start_physics_thread();
  EXPECT_TRUE(wait_until([this, body_id]() { return sim_->data()->xfrc_applied[body_id * 6 + 0] == 1.0; }))
      << "pre_step callback's xfrc_applied write was not applied by the physics loop";
  EXPECT_DOUBLE_EQ(sim_->data()->xfrc_applied[body_id * 6 + 1], 2.0);
  EXPECT_DOUBLE_EQ(sim_->data()->xfrc_applied[body_id * 6 + 2], 3.0);
}

TEST_F(MujocoSimulationTest, PauseStepUnpause)
{
  ASSERT_TRUE(initialize_sim());

  // Start the sim, confirm it is stepping, then pause it and wait for the time to settle
  ASSERT_TRUE(start_paused()) << "Simulation did not start stepping and pause";

  // Once paused, time should not advance
  const double time_after_pause = sim_->data()->time;
  ASSERT_TRUE(wait_until([&]() { return sim_->data()->time != time_after_pause; }, std::chrono::milliseconds(200)) ==
              false)
      << "Time should not advance while paused";

  // Next step the simulation by 10 steps
  const uint32_t num_steps = 10;
  auto step_future = request_steps(num_steps);
  ASSERT_EQ(step_future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  ASSERT_TRUE(step_future.get()->success);

  const double expected_time = time_after_pause + num_steps * sim_->model()->opt.timestep;
  EXPECT_NEAR(sim_->data()->time, expected_time, TEST_TOLERANCE)
      << "Time should advance by exactly " << num_steps << " steps";

  // Verify still paused after stepping
  const double time_after_step = sim_->data()->time;
  ASSERT_TRUE(wait_until([&]() { return sim_->data()->time != time_after_step; }, std::chrono::milliseconds(200)) ==
              false)
      << "Time should not advance after steps complete";

  // The simulation, confirm the sim restarts
  ASSERT_TRUE(set_paused(false));
  ASSERT_TRUE(wait_until([&]() { return sim_->data()->time > time_after_step; }))
      << "Time should advance after unpausing";
}

TEST_F(MujocoSimulationTest, SimTimeDoesNotAccumulateRoundingErrors)
{
  ASSERT_TRUE(initialize_sim("", 20.0));
  sim_->start_physics_thread();
  mujoco_ros2_control::MujocoSimulation::ControlState state;
  ASSERT_TRUE(wait_until([&]() {
    sim_->copy_control_state(state);
    return state.time > 5.0;
  }));
  const double timestep = sim_->model()->opt.timestep;
  EXPECT_EQ(state.time, std::round(state.time / timestep) * timestep);
}

// The physics must neither skip ahead of the control loop nor stop short of the end of the period.
TEST_F(MujocoSimulationTest, PhysicsAdvancesExactlyOneControlPeriodPerCommand)
{
  ASSERT_TRUE(initialize_sim());
  const double control_period = 5 * sim_->model()->opt.timestep;
  sim_->sync_with_control(control_period);
  sim_->start_physics_thread();

  mujoco_ros2_control::MujocoSimulation::ControlState state;
  const auto sim_time = [&]() {
    sim_->copy_control_state(state);
    return state.time;
  };
  ASSERT_TRUE(wait_until([&]() { return sim_time() > 0.1; }))
      << "The simulation must run freely before the first command";

  // The first command catches a running simulation, so let it stop at the end of the period
  sim_->control_step_done(sim_time());
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  for (int i = 0; i < 20; ++i)
  {
    const double expected = sim_time() + control_period;
    sim_->control_step_done(sim_time());
    ASSERT_TRUE(wait_until([&]() { return sim_time() > expected - TEST_TOLERANCE; }, std::chrono::seconds(1),
                           std::chrono::milliseconds(1)));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_NEAR(sim_time(), expected, TEST_TOLERANCE) << "after command " << i;
  }
}

TEST_F(MujocoSimulationTest, StepSimulationWaitsForTheControlLoop)
{
  ASSERT_TRUE(initialize_sim());
  const double control_period = 2 * sim_->model()->opt.timestep;
  sim_->sync_with_control(control_period);
  ASSERT_TRUE(start_paused());

  const uint64_t before = sim_->step_count();
  sim_->control_step_done(sim_->data()->time);
  auto step_future = request_steps(4);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(sim_->step_count(), before + 2) << "Stepped past the control period";

  sim_->control_step_done(sim_->data()->time);
  ASSERT_EQ(step_future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  EXPECT_TRUE(step_future.get()->success);
  EXPECT_EQ(sim_->step_count(), before + 4);
}

// Resuming re-synchronizes the simulation with the wall time by taking a step, which must respect the period as well.
TEST_F(MujocoSimulationTest, ResumingDoesNotStepPastTheControlPeriod)
{
  ASSERT_TRUE(initialize_sim());
  const double control_period = 5 * sim_->model()->opt.timestep;
  sim_->sync_with_control(control_period);
  ASSERT_TRUE(start_paused());
  ASSERT_TRUE(set_paused(true)) << "Creates the client before the simulation is held";

  const uint64_t before = sim_->step_count();
  sim_->control_step_done(sim_->data()->time - control_period);
  {
    // Hold the physics thread at a point where it still considers the simulation paused
    const std::unique_lock<std::recursive_mutex> lock(sim_->mutex());
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_TRUE(set_paused(false));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  EXPECT_EQ(sim_->step_count(), before) << "Stepped without a command for this control period";
}

TEST_F(MujocoSimulationTest, PhysicsRunsFreelyWhenTheControlLoopGoesSilent)
{
  ASSERT_TRUE(initialize_sim());
  sim_->sync_with_control(sim_->model()->opt.timestep);
  sim_->start_physics_thread();
  ASSERT_TRUE(wait_until([this]() { return sim_->step_count() > 10; }));

  sim_->control_step_done(sim_->data()->time);
  const uint64_t before = sim_->step_count();
  EXPECT_TRUE(wait_until([&]() { return sim_->step_count() > before + 100; })) << "The simulation is stuck";
}

TEST_F(MujocoSimulationTest, PausingEndsAWaitWithoutTimeout)
{
  ASSERT_TRUE(initialize_sim());
  sim_->sync_with_control(sim_->model()->opt.timestep, 0.0);
  sim_->start_physics_thread();
  ASSERT_TRUE(wait_until([this]() { return sim_->step_count() > 10; }));
  sim_->control_step_done(sim_->data()->time);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));

  ASSERT_TRUE(set_paused(true));
  sim_->acquire_data_snapshot();
  {
    const std::unique_lock<std::recursive_mutex> lock(sim_->mutex());
    sim_->data()->qpos[0] = 0.25;
  }
  EXPECT_TRUE(wait_until([this]() { return sim_->acquire_data_snapshot()->qpos[0] == 0.25; }, std::chrono::seconds(1)))
      << "The physics loop is still waiting for the control loop";
}

// Loading a state can move the sim time back to where the last command still applies.
TEST_F(MujocoSimulationTest, WaitingPhysicsNoticesThatTheSimTimeWentBack)
{
  ASSERT_TRUE(initialize_sim());
  sim_->sync_with_control(sim_->model()->opt.timestep);
  sim_->start_physics_thread();
  ASSERT_TRUE(wait_until([this]() { return sim_->data()->time > 0.2; }));

  mjData* earlier = nullptr;
  sim_->copy_physics_data(earlier);
  sim_->control_step_done(earlier->time);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  const uint64_t before = sim_->step_count();
  earlier->time -= 0.1;
  sim_->overwrite_physics_data(earlier);
  mj_deleteData(earlier);
  EXPECT_TRUE(wait_until([&]() { return sim_->step_count() > before; }, std::chrono::milliseconds(40),
                         std::chrono::milliseconds(1)))
      << "Still waiting at the previous sim time";
}

// The physics may compute the part of a step that does not depend on the command while it waits for the command. The
// result must be the same as that of a plain mj_step(), whatever the integrator and the plugins do.
class SynchronizedStepsTest : public MujocoSimulationTest, public ::testing::WithParamInterface<std::tuple<int, bool>>
{
};

TEST_P(SynchronizedStepsTest, MatchPlainSteps)
{
  const auto [integrator, plugin_moves_joint] = GetParam();
  const auto swing = [](mjData* data) { data->qpos[0] = std::sin(10.0 * data->time); };
  ASSERT_TRUE(initialize_sim());
  const_cast<mjModel*>(sim_->model())->opt.integrator = integrator;
  const double timestep = sim_->model()->opt.timestep;
  sim_->sync_with_control(timestep);
  if (plugin_moves_joint)
  {
    sim_->set_pre_step_callback(swing);
  }

  mjData* control = nullptr;
  sim_->copy_physics_data(control);
  mjData* expected = nullptr;
  mujoco_ros2_control::MujocoSimulation::ControlState state;
  const auto step_with_command = [&](double command) {
    control->ctrl[0] = command;
    const double start = state.time;
    sim_->apply_control_data(control);
    sim_->control_step_done(state.time);
    return wait_until(
        [&]() {
          sim_->copy_control_state(state);
          return state.time > start + 0.5 * timestep;
        },
        std::chrono::seconds(1), std::chrono::milliseconds(1));
  };
  sim_->start_physics_thread();
  ASSERT_TRUE(wait_until([&]() { return sim_->step_count() > 10; }));
  sim_->copy_control_state(state);
  ASSERT_TRUE(step_with_command(0.0));
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  sim_->copy_control_state(state);

  sim_->copy_physics_data(expected);
  for (int i = 0; i < 100; ++i)
  {
    expected->ctrl[0] = 5.0 * std::cos(0.1 * i);
    if (plugin_moves_joint)
    {
      swing(expected);
    }
    mj_step(sim_->model(), expected);
    ASSERT_TRUE(step_with_command(expected->ctrl[0]));
    ASSERT_NEAR(state.time, expected->time, TEST_TOLERANCE);
    ASSERT_NEAR(state.qpos[0], expected->qpos[0], 1e-9) << "after step " << i;
    ASSERT_NEAR(state.qvel[0], expected->qvel[0], 1e-9) << "after step " << i;
  }
  mj_deleteData(control);
  mj_deleteData(expected);
}

INSTANTIATE_TEST_SUITE_P(IntegratorsWithAndWithoutPlugin, SynchronizedStepsTest,
                         ::testing::Combine(::testing::Values(mjINT_EULER, mjINT_RK4, mjINT_IMPLICITFAST),
                                            ::testing::Bool()));

// The clock is updated directly and by /clock. A message that arrives late must not set it back, because the control
// loop would compute with a negative period.
TEST_F(MujocoSimulationTest, ControlClockNeverGoesBack)
{
  ASSERT_TRUE(initialize_sim("", 20.0));
  const auto control_node = attach_control_node();
  const auto clock = control_node->get_clock();

  std::atomic<bool> done{ false };
  int steps_back = 0;
  int advances = 0;
  std::thread reader([&]() {
    rcl_time_point_value_t latest = 0;
    while (!done)
    {
      const auto now = clock->now().nanoseconds();
      steps_back += now < latest;
      advances += now > latest;
      latest = now;
    }
  });
  sim_->start_physics_thread();
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  run_control_loop_while([&]() { return std::chrono::steady_clock::now() < end; });
  done = true;
  reader.join();
  EXPECT_EQ(steps_back, 0);
  EXPECT_GT(advances, 2000) << "Only updated by the 1000 messages of this second";
}

// Sending a message for every step limits the speed of the simulation, so /clock has a maximum rate. Its last message
// must still be the current time when the simulation stops.
TEST_F(MujocoSimulationTest, ClockTopicHasAMaximumRate)
{
  ASSERT_TRUE(initialize_sim("", 20.0));
  std::atomic<int> messages{ 0 };
  std::atomic<double> last_time{ 0.0 };
  auto subscription = node_->create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::QoS(1000), [&](const rosgraph_msgs::msg::Clock& message) {
        ++messages;
        last_time = rclcpp::Time(message.clock).seconds();
      });
  const auto start = std::chrono::steady_clock::now();
  const auto control_node = attach_control_node();
  sim_->start_physics_thread();
  ASSERT_TRUE(wait_until([&]() { return sim_->step_count() > 0; }));
  run_control_loop_while([&]() { return sim_->step_count() < 2000; });
  ASSERT_TRUE(set_paused(true));
  ASSERT_TRUE(wait_for_pause());
  const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_LE(messages, elapsed.count() + 10) << "for " << sim_->step_count() << " steps";
  EXPECT_GT(messages, 0);
  EXPECT_TRUE(wait_until([&]() { return std::abs(last_time - sim_->data()->time) < TEST_TOLERANCE; }))
      << last_time << " instead of " << sim_->data()->time;
}

// The realtime publisher drops a message while it still sends the previous one. Drops are counted, and the last time
// must still be sent.
TEST_F(MujocoSimulationTest, DroppedClockMessagesAreCountedAndTheLastTimeIsSent)
{
  ASSERT_TRUE(initialize_sim("", 100.0));
  std::atomic<double> last_time{ 0.0 };
  auto subscription = node_->create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::QoS(1000),
      [&](const rosgraph_msgs::msg::Clock& message) { last_time = rclcpp::Time(message.clock).seconds(); });
  EXPECT_EQ(sim_->dropped_clock_messages(), 0u);
  // Without a control clock every step sends a message, which is faster than they can be published
  sim_->start_physics_thread();
  EXPECT_TRUE(wait_until([this]() { return sim_->dropped_clock_messages() > 0; }));
  ASSERT_TRUE(set_paused(true));
  ASSERT_TRUE(wait_for_pause());
  EXPECT_TRUE(wait_until([&]() { return std::abs(last_time - sim_->data()->time) < TEST_TOLERANCE; }))
      << last_time << " instead of " << sim_->data()->time;
}

TEST_F(MujocoSimulationTest, ShutdownUnblocksPendingStepSimulation)
{
  // Ensures that shutdowns are clean even if there are pending steps in the physics simulation loop.
  ASSERT_TRUE(initialize_sim());
  ASSERT_TRUE(start_paused());

  // Definitely more steps than are possible to run during the tests... so this should leave things running
  auto step_future = request_steps(100000);
  const uint64_t before = sim_->step_count();
  ASSERT_TRUE(wait_until([&]() { return sim_->step_count() > before + 10; })) << "Steps were not executed";

  sim_->shutdown();

  const bool returned = step_future.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
  if (!returned)
  {
    // Release the stuck callback so TearDown does not wait out the step timeout.
    set_paused(false);
  }
  ASSERT_TRUE(returned) << "step_simulation still blocked after shutdown()";
  EXPECT_FALSE(step_future.get()->success);
}

TEST_F(MujocoSimulationTest, StepSimulationAfterShutdownReturnsImmediately)
{
  ASSERT_TRUE(initialize_sim());
  ASSERT_TRUE(start_paused());
  sim_->shutdown();

  auto step_future = request_steps(5);
  ASSERT_EQ(step_future.wait_for(std::chrono::seconds(3)), std::future_status::ready)
      << "step_simulation blocked after shutdown()";
  EXPECT_FALSE(step_future.get()->success);
}

TEST_F(MujocoSimulationTest, ResumeAbortDuringStepDoesNotUnderflowPendingSteps)
{
  // There is a potential failure between setting and decremending pending steps. We can force
  // that setup by resuming it from inside the callback, then check that it doesn't crash the
  // simulation.
  ASSERT_TRUE(initialize_sim());

  std::atomic<bool> fired{ true };  // disarmed until the sim is paused
  std::atomic<bool> callback_ok{ true };
  sim_->set_pre_step_callback([&](mjData*) {
    if (!fired.exchange(true))
    {
      callback_ok = set_paused(false) && set_paused(true);
    }
  });

  ASSERT_TRUE(start_paused());
  fired = false;  // arm now that the test thread owns pause_client_

  auto step_future = request_steps(100);
  ASSERT_EQ(step_future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  EXPECT_FALSE(step_future.get()->success) << "steps should have been aborted by the resume";
  ASSERT_TRUE(fired.load());
  ASSERT_TRUE(callback_ok.load());

  // With no step request outstanding the step counter must settle.
  EXPECT_TRUE(wait_for_pause()) << "physics keeps stepping while paused, pending_steps_ underflowed";
}

TEST_F(MujocoSimulationTest, ResetWorldTest)
{
  ASSERT_TRUE(initialize_sim());

  // Set a known initial state and capture it
  sim_->data()->qpos[0] = 0.0;
  sim_->data()->qvel[0] = 0.0;
  sim_->data()->ctrl[0] = 0.0;
  sim_->capture_initial_state();

  // Kick off the sim and wait for it to start
  sim_->start_physics_thread();
  ASSERT_TRUE(wait_until([this]() { return sim_->data()->time > 0.0; })) << "Simulation did not start stepping";

  // Setup service clients
  auto reset_client = create_client<mujoco_ros2_control_msgs::srv::ResetWorld>(service_namespace() + "/reset_world");
  ASSERT_TRUE(reset_client->wait_for_service(std::chrono::seconds(5))) << "reset_world service not found";

  // Let the simulation run so state drifts from initial
  ASSERT_TRUE(wait_until([this]() { return sim_->data()->time > 0.5; }));
  EXPECT_NE(sim_->data()->qpos[0], 0.0) << "Is the simulation not running?";

  // Record the clock time before reset
  const double time_before_reset = sim_->data()->time;
  EXPECT_GT(time_before_reset, 0.0);

  // Pause before resetting so we can inspect state without it changing
  ASSERT_TRUE(set_paused(true));

  // Wait for pause to take effect
  ASSERT_TRUE(wait_for_pause()) << "Simulation did not pause";

  // Call reset_world with no keyframe (resets to captured initial state)
  auto reset_req = std::make_shared<mujoco_ros2_control_msgs::srv::ResetWorld::Request>();
  auto reset_future = reset_client->async_send_request(reset_req);
  ASSERT_EQ(reset_future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto reset_resp = reset_future.get();
  ASSERT_TRUE(reset_resp->success) << "reset_world failed: " << reset_resp->message;

  // Verify state was restored to initial conditions from the start
  EXPECT_NEAR(sim_->data()->qpos[0], 0.0, TEST_TOLERANCE);
  EXPECT_NEAR(sim_->data()->qvel[0], 0.0, TEST_TOLERANCE);
  EXPECT_NEAR(sim_->data()->ctrl[0], 0.0, TEST_TOLERANCE);

  // Verify applied forces were cleared
  EXPECT_DOUBLE_EQ(sim_->data()->qfrc_applied[0], 0.0) << "qfrc_applied should be zero after reset";
  for (int i = 0; i < 6 * sim_->model()->nbody; ++i)
  {
    EXPECT_DOUBLE_EQ(sim_->data()->xfrc_applied[i], 0.0) << "xfrc_applied[" << i << "] should be zero after reset";
  }

  // Verify clock was NOT reset (continuity preserved)
  EXPECT_GE(sim_->data()->time, time_before_reset) << "Clock should not go backwards after reset";

  // Unpause and verify simulation continues from the reset state
  ASSERT_TRUE(set_paused(false));

  const double time_after_reset = sim_->data()->time;
  ASSERT_TRUE(wait_until([&]() { return sim_->data()->time > time_after_reset; }))
      << "Time should advance after unpausing post-reset";
}

TEST_F(MujocoSimulationTest, ResetWorldRestoresEqualityConstraintActivation)
{
  ASSERT_TRUE(initialize_sim());

  const int eq_id = mj_name2id(sim_->model(), mjOBJ_EQUALITY, "test_weld");
  ASSERT_NE(eq_id, -1);
  ASSERT_EQ(sim_->model()->eq_active0[eq_id], 0) << "test_weld must be authored inactive";
  ASSERT_EQ(sim_->data()->eq_active[eq_id], 0);

  sim_->capture_initial_state();

  // Simulate a plugin activating the constraint at runtime (e.g. a vacuum gripper engaging
  // a weld); a world reset must restore the activation to the MJCF-authored default.
  sim_->data()->eq_active[eq_id] = 1;
  sim_->reset_world_state(true);

  EXPECT_EQ(sim_->data()->eq_active[eq_id], 0)
      << "eq_active should be restored to its MJCF default (eq_active0) on world reset";
}

TEST_F(MujocoSimulationTest, ResetWorldJointStateOverrides)
{
  ASSERT_TRUE(initialize_sim());

  // Capture a known initial state, then drift away from it.
  sim_->data()->qpos[0] = 0.0;
  sim_->data()->qvel[0] = 0.0;
  sim_->capture_initial_state();
  sim_->data()->qpos[0] = 0.3;
  sim_->data()->qvel[0] = 2.0;

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::ResetWorld>(ns + "/reset_world");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::ResetWorld::Request>();
  req->state_overrides.joint_states.name = { "hinge" };
  req->state_overrides.joint_states.position = { 0.7 };
  req->state_overrides.joint_states.velocity = { 0.25 };

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  ASSERT_TRUE(resp->success) << resp->message;

  EXPECT_DOUBLE_EQ(sim_->data()->qpos[0], 0.7) << "Override should win over the restored initial position";
  EXPECT_DOUBLE_EQ(sim_->data()->qvel[0], 0.25) << "Override should win over the restored initial velocity";
}

TEST_F(MujocoSimulationTest, ResetWorldKeyframeAndOverrides)
{
  ASSERT_TRUE(initialize_sim());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::ResetWorld>(ns + "/reset_world");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  mujoco_ros2_control_msgs::msg::FreeJointState free_override;
  free_override.name = "free_object_2";
  free_override.pose.pose.position.x = 5.0;
  free_override.pose.pose.position.y = 6.0;
  free_override.pose.pose.position.z = 7.0;
  free_override.pose.pose.orientation.w = 1.0;

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::ResetWorld::Request>();
  req->keyframe = "home";  // hinge=0.5, free_object at (1,0,1), free_object_2 at (2,0,1)
  req->state_overrides.joint_states.name = { "hinge" };
  req->state_overrides.joint_states.position = { 0.25 };
  req->state_overrides.free_joints.push_back(free_override);

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  ASSERT_TRUE(resp->success) << resp->message;

  // Overridden entries take their override values, everything else keeps the keyframe values.
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[0], 0.25);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[1], 1.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[2], 0.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[3], 1.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[8], 5.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[9], 6.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[10], 7.0);
  // Unset twist in the free-joint override comes to rest, like set_free_joint_state.
  for (int i = 7; i < 13; ++i)
  {
    EXPECT_DOUBLE_EQ(sim_->data()->qvel[i], 0.0) << "qvel[" << i << "] should be zero";
  }
}

TEST_F(MujocoSimulationTest, ResetWorldOverridesResolveFramesAfterReset)
{
  ASSERT_TRUE(initialize_sim());

  // Move "free_object" away from its keyframe pose so pre-reset and post-reset frame
  // resolution give different answers.
  sim_->data()->qpos[1] = 10.0;
  mj_forward(sim_->model(), sim_->data());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::ResetWorld>(ns + "/reset_world");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  mujoco_ros2_control_msgs::msg::FreeJointState free_override;
  free_override.name = "free_object_2";
  free_override.pose.header.frame_id = "free_object";
  free_override.pose.pose.position.x = 0.5;
  free_override.pose.pose.orientation.w = 1.0;

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::ResetWorld::Request>();
  req->keyframe = "home";  // puts free_object at (1,0,1)
  req->state_overrides.free_joints.push_back(free_override);

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  ASSERT_TRUE(resp->success) << resp->message;

  // Resolved against free_object's post-reset pose (1,0,1), not its pre-reset pose (10,0,1).
  EXPECT_NEAR(sim_->data()->qpos[8], 1.5, TEST_TOLERANCE);
  EXPECT_NEAR(sim_->data()->qpos[9], 0.0, TEST_TOLERANCE);
  EXPECT_NEAR(sim_->data()->qpos[10], 1.0, TEST_TOLERANCE);
}

TEST_F(MujocoSimulationTest, ResetWorldInvalidOverrides)
{
  ASSERT_TRUE(initialize_sim());

  sim_->data()->qpos[0] = 0.0;
  sim_->capture_initial_state();
  sim_->data()->qpos[0] = 0.3;

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::ResetWorld>(ns + "/reset_world");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::ResetWorld::Request>();
  req->state_overrides.joint_states.name = { "hinge", "nonexistent_joint" };
  req->state_overrides.joint_states.position = { 0.7, 0.1 };

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  EXPECT_FALSE(resp->success);
  EXPECT_FALSE(resp->message.empty());
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[0], 0.3) << "An invalid override must leave the world un-reset";
}

TEST_F(MujocoSimulationTest, ResetWorldMalformedOverrides)
{
  ASSERT_TRUE(initialize_sim());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::ResetWorld>(ns + "/reset_world");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  // Mismatched position length.
  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::ResetWorld::Request>();
  req->state_overrides.joint_states.name = { "hinge" };
  req->state_overrides.joint_states.position = { 0.1, 0.2 };
  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  EXPECT_FALSE(resp->success);
  EXPECT_FALSE(resp->message.empty());

  // Effort overrides are not supported.
  req = std::make_shared<mujoco_ros2_control_msgs::srv::ResetWorld::Request>();
  req->state_overrides.joint_states.name = { "hinge" };
  req->state_overrides.joint_states.effort = { 1.0 };
  future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  resp = future.get();
  EXPECT_FALSE(resp->success);
  EXPECT_FALSE(resp->message.empty());
}

TEST_F(MujocoSimulationTest, ResetWorldFreeJointInJointState)
{
  ASSERT_TRUE(initialize_sim());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::ResetWorld>(ns + "/reset_world");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::ResetWorld::Request>();
  req->state_overrides.joint_states.name = { "free_object_joint" };
  req->state_overrides.joint_states.position = { 1.0 };

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  EXPECT_FALSE(resp->success);
  EXPECT_NE(resp->message.find("state_overrides.free_joints"), std::string::npos)
      << "Message should point free joints at the state_overrides.free_joints field, got: " << resp->message;
}

TEST_F(MujocoSimulationTest, SetFreeJointStateSetsPoseAndVelocity)
{
  ASSERT_TRUE(initialize_sim());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::SetFreeJointState>(ns + "/set_free_joint_state");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5))) << "set_free_joint_state service not found";

  // Before the service call
  const int qpos_adr = 1;
  const int qvel_adr = 1;
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr + 0], 1.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr + 1], 0.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr + 2], 1.0);
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 3], 1.0, TEST_TOLERANCE);  // w
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 4], 0.0, TEST_TOLERANCE);  // x
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 5], 0.0, TEST_TOLERANCE);  // y
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 6], 0.0, TEST_TOLERANCE);  // z

  EXPECT_DOUBLE_EQ(sim_->data()->qvel[qvel_adr + 0], 0.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qvel[qvel_adr + 5], 0.0);

  mujoco_ros2_control_msgs::msg::FreeJointState entry;
  entry.name = "free_object";
  entry.pose.pose.position.x = 2.0;
  entry.pose.pose.position.y = 3.0;
  entry.pose.pose.position.z = 4.0;
  entry.pose.pose.orientation.w = std::sqrt(0.5);
  entry.pose.pose.orientation.x = std::sqrt(0.5);
  entry.pose.pose.orientation.y = 0.0;
  entry.pose.pose.orientation.z = 0.0;
  entry.twist.twist.linear.x = 0.1;
  entry.twist.twist.angular.z = 0.2;

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::SetFreeJointState::Request>();
  req->free_joints.push_back(entry);

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  ASSERT_TRUE(resp->success) << resp->message;

  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr + 0], 2.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr + 1], 3.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr + 2], 4.0);
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 3], std::sqrt(0.5), TEST_TOLERANCE);  // w
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 4], std::sqrt(0.5), TEST_TOLERANCE);  // x
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 5], 0.0, TEST_TOLERANCE);             // y
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 6], 0.0, TEST_TOLERANCE);             // z

  EXPECT_DOUBLE_EQ(sim_->data()->qvel[qvel_adr + 0], 0.1);
  EXPECT_DOUBLE_EQ(sim_->data()->qvel[qvel_adr + 5], 0.2);
}

TEST_F(MujocoSimulationTest, SetFreeJointStateDefaultsToZeroVelocity)
{
  ASSERT_TRUE(initialize_sim());

  // Give the free object a non-zero velocity before resetting.
  sim_->data()->qvel[1] = 5.0;

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::SetFreeJointState>(ns + "/set_free_joint_state");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  mujoco_ros2_control_msgs::msg::FreeJointState entry;
  entry.name = "free_object";
  entry.pose.pose.position.z = 2.0;
  // twist left at its default (all-zero) -- object should come to rest.

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::SetFreeJointState::Request>();
  req->free_joints.push_back(entry);

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  ASSERT_TRUE(future.get()->success);

  for (int i = 1; i < 7; ++i)
  {
    EXPECT_DOUBLE_EQ(sim_->data()->qvel[i], 0.0) << "qvel[" << i << "] should be reset to zero";
  }
}

TEST_F(MujocoSimulationTest, SetFreeJointStateRejectsUnknownBody)
{
  ASSERT_TRUE(initialize_sim());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::SetFreeJointState>(ns + "/set_free_joint_state");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  mujoco_ros2_control_msgs::msg::FreeJointState entry;
  entry.name = "nonexistent_body";

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::SetFreeJointState::Request>();
  req->free_joints.push_back(entry);

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  EXPECT_FALSE(resp->success);
  EXPECT_FALSE(resp->message.empty());
}

TEST_F(MujocoSimulationTest, SetFreeJointStateRejectsNonFreeBody)
{
  ASSERT_TRUE(initialize_sim());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::SetFreeJointState>(ns + "/set_free_joint_state");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  mujoco_ros2_control_msgs::msg::FreeJointState entry;
  entry.name = "pendulum";  // driven by a hinge joint, not a free joint

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::SetFreeJointState::Request>();
  req->free_joints.push_back(entry);

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  EXPECT_FALSE(resp->success);
  EXPECT_FALSE(resp->message.empty());
}

TEST_F(MujocoSimulationTest, SetFreeJointStateRelativeToBody)
{
  ASSERT_TRUE(initialize_sim());

  // Rotate "pendulum" 90 degrees about Y, so its world pose becomes pos=(0,0,1),
  // quat=(cos45,0,sin45,0).
  sim_->data()->qpos[0] = M_PI_2;
  mj_forward(sim_->model(), sim_->data());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::SetFreeJointState>(ns + "/set_free_joint_state");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  mujoco_ros2_control_msgs::msg::FreeJointState entry;
  entry.name = "free_object";
  entry.pose.header.frame_id = "pendulum";
  entry.pose.pose.position.x = 1.0;  // rotated 90 deg about Y: (1,0,0) -> (0,0,-1)
  entry.pose.pose.orientation.w = 1.0;
  // twist.header.frame_id left empty: world frame, independent of pose's reference frame.
  entry.twist.twist.linear.x = 5.0;

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::SetFreeJointState::Request>();
  req->free_joints.push_back(entry);

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  ASSERT_TRUE(resp->success) << resp->message;

  const int qpos_adr = 1;
  const int qvel_adr = 1;
  // world_pos = ref_pos(0,0,1) + rotate(rel_pos(1,0,0)) = (0,0,0)
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 0], 0.0, TEST_TOLERANCE);
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 1], 0.0, TEST_TOLERANCE);
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 2], 0.0, TEST_TOLERANCE);
  // world_quat = ref_quat * identity = ref_quat = (cos45, 0, sin45, 0)
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 3], std::sqrt(0.5), TEST_TOLERANCE);  // w
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 4], 0.0, TEST_TOLERANCE);             // x
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 5], std::sqrt(0.5), TEST_TOLERANCE);  // y
  EXPECT_NEAR(sim_->data()->qpos[qpos_adr + 6], 0.0, TEST_TOLERANCE);             // z
  // twist stayed in the world frame.
  EXPECT_NEAR(sim_->data()->qvel[qvel_adr + 0], 5.0, TEST_TOLERANCE);
}

TEST_F(MujocoSimulationTest, SetFreeJointStateRelativeToBodyRotatesTwist)
{
  ASSERT_TRUE(initialize_sim());

  // Same rotated "pendulum" setup as SetFreeJointStateRelativeToBody, but here it is the
  // twist's reference frame -- pose.header.frame_id is left empty (world) to show they
  // resolve independently.
  sim_->data()->qpos[0] = M_PI_2;
  mj_forward(sim_->model(), sim_->data());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::SetFreeJointState>(ns + "/set_free_joint_state");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  mujoco_ros2_control_msgs::msg::FreeJointState entry;
  entry.name = "free_object";
  entry.twist.header.frame_id = "pendulum";
  entry.twist.twist.linear.x = 1.0;   // rotated 90 deg about Y: (1,0,0) -> (0,0,-1)
  entry.twist.twist.angular.x = 1.0;  // rotated 90 deg about Y: (1,0,0) -> (0,0,-1)

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::SetFreeJointState::Request>();
  req->free_joints.push_back(entry);

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  ASSERT_TRUE(resp->success) << resp->message;

  const int qvel_adr = 1;
  EXPECT_NEAR(sim_->data()->qvel[qvel_adr + 0], 0.0, TEST_TOLERANCE);
  EXPECT_NEAR(sim_->data()->qvel[qvel_adr + 1], 0.0, TEST_TOLERANCE);
  EXPECT_NEAR(sim_->data()->qvel[qvel_adr + 2], -1.0, TEST_TOLERANCE);
  EXPECT_NEAR(sim_->data()->qvel[qvel_adr + 3], 0.0, TEST_TOLERANCE);
  EXPECT_NEAR(sim_->data()->qvel[qvel_adr + 4], 0.0, TEST_TOLERANCE);
  EXPECT_NEAR(sim_->data()->qvel[qvel_adr + 5], -1.0, TEST_TOLERANCE);
}

TEST_F(MujocoSimulationTest, SetFreeJointStateRejectsUnknownPoseFrame)
{
  ASSERT_TRUE(initialize_sim());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::SetFreeJointState>(ns + "/set_free_joint_state");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  const int qpos_adr = 1;
  const double original_x = sim_->data()->qpos[qpos_adr + 0];

  mujoco_ros2_control_msgs::msg::FreeJointState entry;
  entry.name = "free_object";
  entry.pose.header.frame_id = "nonexistent_body";
  entry.pose.pose.position.x = 5.0;

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::SetFreeJointState::Request>();
  req->free_joints.push_back(entry);

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  EXPECT_FALSE(resp->success);
  EXPECT_FALSE(resp->message.empty());
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr + 0], original_x);
}

TEST_F(MujocoSimulationTest, SetFreeJointStateRejectsUnknownTwistFrame)
{
  ASSERT_TRUE(initialize_sim());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::SetFreeJointState>(ns + "/set_free_joint_state");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  const int qpos_adr = 1;
  const int qvel_adr = 1;
  const double original_x = sim_->data()->qpos[qpos_adr + 0];
  const double original_qvel_x = sim_->data()->qvel[qvel_adr + 0];

  mujoco_ros2_control_msgs::msg::FreeJointState entry;
  entry.name = "free_object";
  entry.pose.pose.position.x = 5.0;  // valid, world-frame pose -- must not be applied either
  entry.twist.header.frame_id = "nonexistent_body";
  entry.twist.twist.linear.x = 1.0;

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::SetFreeJointState::Request>();
  req->free_joints.push_back(entry);

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  EXPECT_FALSE(resp->success);
  EXPECT_FALSE(resp->message.empty());
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr + 0], original_x);
  EXPECT_DOUBLE_EQ(sim_->data()->qvel[qvel_adr + 0], original_qvel_x);
}

TEST_F(MujocoSimulationTest, SetFreeJointStateSetsMultipleBodies)
{
  ASSERT_TRUE(initialize_sim());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::SetFreeJointState>(ns + "/set_free_joint_state");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  // Resolve addresses per body rather than hardcoding, since "free_object_2" sits after
  // "free_object" (qpos 8 / qvel 7) in the model's qpos/qvel layout.
  const int free_object_id = mj_name2id(sim_->model(), mjOBJ_BODY, "free_object");
  const int free_object_2_id = mj_name2id(sim_->model(), mjOBJ_BODY, "free_object_2");
  ASSERT_NE(free_object_id, -1);
  ASSERT_NE(free_object_2_id, -1);

  auto qpos_adr_for = [&](int body_id) {
    for (int i = 0; i < sim_->model()->njnt; ++i)
    {
      if (sim_->model()->jnt_bodyid[i] == body_id && sim_->model()->jnt_type[i] == mjJNT_FREE)
      {
        return sim_->model()->jnt_qposadr[i];
      }
    }
    return -1;
  };
  auto qvel_adr_for = [&](int body_id) {
    for (int i = 0; i < sim_->model()->njnt; ++i)
    {
      if (sim_->model()->jnt_bodyid[i] == body_id && sim_->model()->jnt_type[i] == mjJNT_FREE)
      {
        return sim_->model()->jnt_dofadr[i];
      }
    }
    return -1;
  };

  const int qpos_adr_1 = qpos_adr_for(free_object_id);
  const int qvel_adr_1 = qvel_adr_for(free_object_id);
  const int qpos_adr_2 = qpos_adr_for(free_object_2_id);
  const int qvel_adr_2 = qvel_adr_for(free_object_2_id);
  ASSERT_NE(qpos_adr_1, -1);
  ASSERT_NE(qpos_adr_2, -1);

  mujoco_ros2_control_msgs::msg::FreeJointState entry_1;
  entry_1.name = "free_object";
  entry_1.pose.pose.position.x = 2.0;
  entry_1.pose.pose.position.y = 3.0;
  entry_1.pose.pose.position.z = 4.0;
  entry_1.pose.pose.orientation.w = 1.0;
  entry_1.twist.twist.linear.x = 0.1;

  mujoco_ros2_control_msgs::msg::FreeJointState entry_2;
  entry_2.name = "free_object_2";
  entry_2.pose.pose.position.x = 5.0;
  entry_2.pose.pose.position.y = 6.0;
  entry_2.pose.pose.position.z = 7.0;
  entry_2.pose.pose.orientation.w = 1.0;
  entry_2.twist.twist.linear.y = 0.2;

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::SetFreeJointState::Request>();
  req->free_joints.push_back(entry_1);
  req->free_joints.push_back(entry_2);

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  ASSERT_TRUE(resp->success) << resp->message;

  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr_1 + 0], 2.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr_1 + 1], 3.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr_1 + 2], 4.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qvel[qvel_adr_1 + 0], 0.1);

  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr_2 + 0], 5.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr_2 + 1], 6.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr_2 + 2], 7.0);
  EXPECT_DOUBLE_EQ(sim_->data()->qvel[qvel_adr_2 + 1], 0.2);
}

TEST_F(MujocoSimulationTest, SetFreeJointStateRejectsBatchAtomically)
{
  ASSERT_TRUE(initialize_sim());

  const std::string ns = std::string(node_->get_fully_qualified_name());
  auto client = create_client<mujoco_ros2_control_msgs::srv::SetFreeJointState>(ns + "/set_free_joint_state");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  const int qpos_adr = 1;
  const double original_x = sim_->data()->qpos[qpos_adr + 0];

  // The invalid second entry must reject the whole batch, leaving the first untouched.
  mujoco_ros2_control_msgs::msg::FreeJointState valid_entry;
  valid_entry.name = "free_object";
  valid_entry.pose.pose.position.x = 42.0;

  mujoco_ros2_control_msgs::msg::FreeJointState invalid_entry;
  invalid_entry.name = "nonexistent_body";

  auto req = std::make_shared<mujoco_ros2_control_msgs::srv::SetFreeJointState::Request>();
  req->free_joints.push_back(valid_entry);
  req->free_joints.push_back(invalid_entry);

  auto future = client->async_send_request(req);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  auto resp = future.get();
  EXPECT_FALSE(resp->success);
  EXPECT_FALSE(resp->message.empty());
  EXPECT_DOUBLE_EQ(sim_->data()->qpos[qpos_adr + 0], original_x)
      << "Valid entry must not be applied when another entry in the same batch is invalid";
}

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  return result;
}
