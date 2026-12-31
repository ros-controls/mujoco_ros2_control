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

#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include "glfw_adapter.h"  // for mj::GlfwAdapter
#include "simulate.h"      // must be on your include path, handled by CMake

#include <mujoco/mujoco.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mujoco_ros2_control_msgs/msg/free_joint_state.hpp>
#include <mujoco_ros2_control_msgs/msg/simulation_state.hpp>
#include <mujoco_ros2_control_msgs/srv/reset_world.hpp>
#include <mujoco_ros2_control_msgs/srv/set_free_joint_state.hpp>
#include <mujoco_ros2_control_msgs/srv/set_pause.hpp>
#include <mujoco_ros2_control_msgs/srv/step_simulation.hpp>
#include <mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "mujoco_ros2_control/control_gate.hpp"

namespace mujoco_ros2_control
{

namespace
{

constexpr double kIdleSleepFraction = 0.2;

}  // namespace

/**
 * @brief Idle sleep used by the physics loop between iterations when not busy-waiting.
 *
 * Scales with the model timestep so small timesteps aren't starved by a fixed sleep:
 * kIdleSleepFraction (20%) of @p timestep, capped at 1 ms.
 *
 * @param timestep MuJoCo model timestep (mjModel::opt.timestep) in seconds.
 * @return Sleep duration in microseconds.
 */
inline std::chrono::microseconds physics_loop_sleep_duration(double timestep)
{
  return std::min(std::chrono::microseconds(1000),
                  std::chrono::microseconds(static_cast<int64_t>(std::llround(timestep * kIdleSleepFraction * 1e6))));
}

/**
 * @brief Wall time at which the physics loop should wake up for its next step.
 *
 * Sleeping until the step is due, instead of polling, lets the core rest without adding latency to the step.
 *
 * @param now Current wall time.
 * @param step_due Wall time at which the next step is due.
 * @param timestep Physics timestep in seconds.
 * @return @p step_due, but at most one @p timestep after @p now so that pause, exit and speed changes are noticed
 * quickly in slow motion as well.
 */
inline std::chrono::steady_clock::time_point physics_loop_wake_time(std::chrono::steady_clock::time_point now,
                                                                    std::chrono::steady_clock::time_point step_due,
                                                                    double timestep)
{
  return std::min(step_due, now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                      std::chrono::duration<double>(timestep)));
}

/**
 * @brief Removes the rounding error from the sim time after a step.
 *
 * MuJoCo adds the timestep to mjData::time in every step, so the error of the sum grows. A control period would then
 * now and then appear one nanosecond too short, and a control loop that sleeps for a full period would miss it.
 *
 * @param sim_time Simulation time (mjData::time) in seconds.
 * @param timestep Physics timestep in seconds.
 * @return The nearest multiple of @p timestep, or @p sim_time if it lies between two steps, e.g. after loading a state.
 */
inline double nearest_step_time(double sim_time, double timestep)
{
  const double step_time = std::round(sim_time / timestep) * timestep;
  return std::abs(step_time - sim_time) < kSimTimeTolerance ? step_time : sim_time;
}

/**
 * @brief Converts simulation time to a ROS time, rounded to the nearest nanosecond.
 *
 * @param sim_time Simulation time (mjData::time) in seconds.
 * @return The equivalent time on the ROS clock.
 */
inline rclcpp::Time sim_time_to_ros(double sim_time)
{
  return rclcpp::Time(static_cast<int64_t>(std::llround(sim_time * 1e9)), RCL_ROS_TIME);
}

/**
 * @brief ROS 2-based container for the mujoco Simulate application.
 *
 * This class wraps the MuJoCo simulation and Simulate application, while providing necessary
 * hooks to the ros2_control system interface to enable interaction with the sim using
 * "normal" ROS 2 constructs.
 *
 * This class is responsible for mujoco model and data, along with threads for the main physics
 * and rendering loops. It also provides several ROS interfaces for interacting with the
 * underlying simulation - including publishing simulated time to /clock, as well as services
 * for pausing, stepping, and resetting the simulation.
 *
 * Importantly, the physics loop is intended to run at whatever speed (relative realtime) is
 * requested by the user. It is important to not interrupt the loop with locking calls that
 * interact with either the physics sim data, `mj_data_`,  or the model, `mj_model_`.
 * Instead, consumers of this class are provided with functions to read all sim data and provide
 * control inputs from their own mjData containers.
 *
 * The functions relevant to interacting with the physics sim's mjData are:
 *
 * `copy_physics_data(...)` will lock the sim and do a full copy of the existing `mj_data_`
 * into the provided container, which can be used as the caller requires. Because the physics
 * loop can hold the sim mutex for a large fraction of a display refresh while it batches
 * steps, this can block the caller and should not be used from latency-sensitive threads.
 *
 * `acquire_data_snapshot()` instead borrows the most recent completed post-step snapshot of
 * `mj_data_`, produced by the physics loop into a separate buffer. Acquiring is a pointer
 * swap under a mutex that is never held for longer than a swap, so the caller performs no
 * scene-sized copy and never waits on physics stepping or refresh. The returned data may
 * lag `mj_data_` by a few timesteps. This is what the hardware interface uses in `write()`.
 *
 * `apply_control_data(...)` will copy control inputs from the provided mjData into staging
 * buffers that the physics loop applies to `mj_data_` immediately before each step.
 * Specifically, it stages `ctrl` and `qfrc_applied`. Both of these values should come from
 * the interfaces consuming this class. This  This only takes the control staging mutex
 * and never blocks on physics stepping.
 *
 * `overwrite_physics_data(...)` will completely replace the data for the sim. Should be used
 * with extreme caution.
 *
 * `set_pre_step_callback(...)` registers a callback which will be triggered in the Physics
 * Loop. It will be called immediately before `mj_step()`, providing direct access to
 * `mj_data_` immediately before progressing the simulation. This gives consumers direct
 * access to access and modify the data immediately before integration. Users should be
 * extremely careful with this callback, as it exposes "god like" powers to the simulation
 * environment and can break, slow down, or otherwise damage the simulation. This should also
 * be used with caution.
 *
 * Thread safety is still somewhat messy, as callers are provided with a simulation mutex that
 * locks the model and data while the actual mujoco engine moves the sim forward. Callers
 * need to be wary of locking that mutex external to this class, as it can have significant
 * consequences on the simulation's speed.
 *
 */
class MujocoSimulation
{
public:
  /**
   * @brief Callback invoked when the simulation's state must be reset.
   *
   * Triggered by the ~/reset_world service or by a any other reset detected in the physics
   * loop. The callback will be run with the sim mutex but after all data has been restored.
   *
   * @param fill_initial_state When true, the caller has not already populated
   *        mj_data_->qpos/qvel/ctrl from a keyframe and the callback should restore the captured
   *        initial state. When false, a keyframe has already been applied.
   */
  using ResetCallback = std::function<void(bool fill_initial_state)>;

  /**
   * @brief Callback function type the `set_pre_step_callback` hook.
   *
   * Called before `mjStep` in the physics loop, use with care.
   *
   * @param data The data from the physics simulation, under thread lock.
   */
  using PreStepCallback = std::function<void(mjData* data)>;

  /**
   * @brief Construct a new Mujoco Simulation object. This is a no-op until initialization.
   */
  MujocoSimulation() = default;

  ~MujocoSimulation();

  /**
   * @brief Construct the Simulate application and start the UI thread (if not headless).
   *
   * This initializes the Simulate app and starts the UI thread in the background (if not
   * running headless). It also sets up required publishers and services using the provided node.
   */
  bool initialize(rclcpp::Node::SharedPtr node, const std::string& model_path, const std::string& mujoco_model_topic,
                  double sim_speed_factor, bool headless, const std::string& camera_tracked_body);

  /**
   * @brief Apply a keyframe to the simulation by name.
   *
   * This locks the simulation mutex and attempts to apply a keyframe by name by calling
   * `mj_resetDataKeyframe`.
   */
  bool apply_keyframe(const std::string& keyframe_name);

  /**
   * @brief Can be called by consumers of this class to store the current state as the "initial" state.
   *
   * In particular, this persises qpos, qvel, and ctrl vectors from the data and writes them into our
   * 'initial_*' vectors.
   */
  void capture_initial_state();

  /**
   * @brief Register a callback function to be called on `reset_world_state`.
   */
  void set_reset_callback(ResetCallback callback);

  /**
   * @brief Register the callback run before every `mj_step()`.
   *
   * See the class documentation for more information. Any function called here will hold
   * the simulation mutex and block the physics loop. Use with care.
   */
  void set_pre_step_callback(PreStepCallback callback);

  /**
   * @brief Start the physics thread. Must be called after load_model().
   */
  void start_physics_thread();

  /**
   * @brief Stop the physics and UI threads if they are running.
   */
  void shutdown();

  /**
   * @brief Accessor for the mujoco model.
   */
  mjModel* model()
  {
    return mj_model_;
  }

  /**
   * @brief Accessor for the raw mujoco simulation data.
   *
   * Users should generally not interact with the physics sim data excepting during setup and
   * other special circumstances. For "normal" processing it is recommended to use
   * `control_data` or other containers populated by `copy_mj_data`.
   */
  mjData* data()
  {
    return mj_data_;
  }

  /**
   * @brief Accessor for the viewer camera.
   *
   * The Simulate app holds a reference to this camera, so it reflects the live view state.
   */
  const mjvCamera& camera() const
  {
    return cam_;
  }

  /**
   * @brief Reset simulation state (qpos/qvel/ctrl/sensors/forces) to the captured initial state.
   *
   * @note Caller must hold the sim mutex.
   */
  void reset_world_state(bool fill_initial_state);

  /**
   * @brief Sets the pose and velocity of one or more free-joint objects, identified by body name.
   *
   * Applied atomically: every entry is validated before anything is written, so a single invalid
   * entry leaves the sim state unchanged. Duplicate body names are applied in order, so the last
   * one wins. See `FreeJointState.msg` for per-entry fields.
   *
   * @param error_message Set to a human-readable description (identifying the offending entry)
   * if this returns false.
   * @return true if every entry was applied; false otherwise, with no data modified.
   */
  bool set_free_joint_states(const std::vector<mujoco_ros2_control_msgs::msg::FreeJointState>& free_joints,
                             std::string& error_message);

  /**
   * @brief Copies `mj_model_` into the provided container in a thread safe way.
   *
   * This locks the sim mutex and will pause the physics loop, so should be used sparingly.
   */
  void copy_physics_model(mjModel*& destination);

  /**
   * @brief Copies the provided mjData into mj_data_ in a thread safe way.
   *
   * @note This will completely overwrite the existing data, use with caution!
   */
  void overwrite_physics_data(mjData* source);

  /**
   * @brief Copies `mj_data_` into the provided container in a thread safe way.
   *
   * This locks the sim mutex and will pause the physics loop, so should be used sparingly.
   * Latency-sensitive callers should use `acquire_data_snapshot` or `copy_control_state` instead.
   * @note: If the destination is null it will be created.
   */
  void copy_physics_data(mjData*& destination);

  /**
   * @brief Borrows the latest completed post-step snapshot of `mj_data_` (producer-pays copying).
   *
   * The physics loop fills snapshot buffers on its own thread; this call only swaps pointers
   * to take ownership of the most recent completed one, so the caller never performs a scene-sized
   * copy and never waits for a stepping batch,or in-process refresh. If no new snapshot has
   * completed since the last call, the same buffer is returned again.
   * Also requests a fresh snapshot for the next call.
   *
   * Ownership contract: there is a single borrower slot. The returned buffer remains valid and
   * is never touched by the physics loop until the next `acquire_data_snapshot()` call, at
   * which point the previous buffer is recycled back to the producer. The borrower may freely
   * write to the buffer (e.g., plugins composing control inputs); all such writes are discarded
   * when the buffer is recycled and refilled. Only one consumer may use this API — concurrent
   * callers would swap each other's buffer out from underneath them.
   * Cold-path consumers that need their own copy should use `copy_physics_data` instead.
   */
  mjData* acquire_data_snapshot();

  /**
   * @brief Small snapshot of the state the hardware interface needs every control cycle.
   *
   * This data structure is much smaller than a full mjData copy, so publishing and copying
   * it is also far cheaper, regardless of scene complexity. Refreshed by the physics loop
   * after every step, immediately before that step's /clock tick, so a consumer woken by a
   * clock tick sees state that is synchronous with (or newer than) that tick's sim time.
   */
  struct ControlState
  {
    mjtNum time{ 0.0 };
    std::vector<mjtNum> qpos;
    std::vector<mjtNum> qvel;
    std::vector<mjtNum> act;
    std::vector<mjtNum> qfrc_actuator;
    std::vector<mjtNum> sensordata;
    std::vector<mjtNum> ctrl;
  };

  /**
   * @brief Copies the latest per-step control state into the provided container.
   *
   * The copy is under a dedicated mutex and is significantly faster than
   * physics stepping or full-mjData copies.
   * This is what the hardware interface uses in `read()` and `write()`.
   */
  void copy_control_state(ControlState& destination);

  /**
   * @brief Stages control fields from `control_data` for the physics loop in a thread safe way.
   *
   * Specifically, copies `control_data->ctrl` and `control_data->qfrc_applied` into staging
   * buffers which the physics loop copies into `mj_data_` immediately before each step. These
   * are the only two fields staged here because both are "held" quantities that persist
   * correctly across a batch of steps. Anything else that requires direct access to simulation
   * data can access it through the `set_pre_step_callback` functions.
   */
  void apply_control_data(mjData* control_data);

  /**
   * @brief Makes the physics loop wait for the control loop at the end of every control period.
   *
   * It takes effect with the first call to control_step_done(). If the control loop then goes silent, the simulation
   * runs freely again until the next call. Must be called before the physics thread starts.
   *
   * @param period Control period in seconds, or zero to never wait.
   * @param timeout Wall time in seconds after which a silent control loop is no longer waited for, or zero to wait
   *        without a limit.
   * @param clock Clock that the control loop sleeps on. While it uses simulation time, it is updated directly after the
   *        steps that send no /clock message, which wakes the control loop without the round trip through the topic.
   *        nullptr to rely on the /clock topic only.
   */
  void sync_with_control(double period, double timeout = 0.1, rclcpp::Clock::SharedPtr clock = nullptr)
  {
    control_gate_.set_control_period(period);
    control_timeout_ = std::chrono::duration<double>(timeout);
    control_clock_ = std::move(clock);
  }

  /**
   * @brief Lets the physics advance one control period past @p state_time.
   *
   * @param state_time ControlState::time of the state from which the staged command was computed.
   */
  void control_step_done(double state_time)
  {
    control_gate_.open_from(state_time);
  }

  /**
   * @brief Accessor for the mutex which locks access to the data and model.
   */
  std::recursive_mutex& mutex() const
  {
    RCLCPP_WARN_EXPRESSION(logger_, sim_mutex_ == nullptr, "Sim recursive mutex is still nullptr");
    return *sim_mutex_;
  }

  /**
   * @brief Returns the number of steps takein by the physics simulation.
   *
   * Equivalent to the step counter that is shown in the simulate UI.
   */
  uint64_t step_count() const
  {
    return step_count_.load();
  }

  /**
   * @brief Returns the number of /clock messages that were not sent because the previous one was still being published.
   */
  uint64_t dropped_clock_messages() const
  {
    return dropped_clock_messages_.load();
  }

private:
  /**
   * @brief Helper function to compose hw interface and simulation provided Cartesian forces.
   *
   * This should be called before stepping the simulation. Assumes the sim mutex is held.
   */
  void apply_staged_control_inputs();

  /**
   * @brief Publishes the per-step control state from `mj_data_`.
   *
   * Called after every mj_step (and forward/reset), before the corresponding /clock tick.
   * Assumes the sim mutex is held; takes the control state mutex.
   */
  void publish_control_state();

  /**
   * @brief Refreshes the consumer-facing snapshot from `mj_data_`.
   *
   * Reclaims the producer-side buffer (clearing snapshot_ready_ if a previous fill was never
   * consumed), fills it outside any shared lock (the sim mutex serializes writers), then
   * raises snapshot_ready_ for the consumer. Assumes the sim mutex is held.
   */
  void refresh_data_snapshot();

  /**
   * @brief Loops the physics simulation until asked to terminate.
   */
  void physics_loop();

  /**
   * @brief Waits until the control loop has staged the command that covers the next step.
   *
   * If it has to wait, it first computes the half of the step that does not depend on the command, so that this work is
   * done by the time the command arrives.
   *
   * Gives up and lets the simulation run freely if the control loop is silent for control_timeout_. Also returns
   * when the simulation is paused, so that a wait without a limit does not block the viewer and the services.
   * Must be called without the sim mutex, so that the control loop, the viewer and the services can progress.
   */
  void wait_for_control();

  /**
   * @brief Point the viewer camera at `camera_tracked_body_`, if one was requested.
   *
   * Must run after the model has been handed to the Simulate app: `LoadOnRenderThread` calls
   * `AlignAndScaleView`, which resets the camera to the default free camera on every new model.
   * Leaves the free camera in place if the body name does not resolve.
   */
  void apply_tracking_camera();

  /**
   * @brief Steps the simulation once with the staged command. Assumes the sim mutex is held.
   *
   * Finishes the step begun by wait_for_control() if the state has not changed since. The result is the same as that of
   * mj_step() in any case, except that the sim time does not accumulate rounding errors.
   */
  void step();

  /**
   * @brief Sets the clock of the control loop to @p time, once it has received the last /clock message.
   *
   * @return false if the clock has to be updated by a /clock message instead, because it does not use simulation time
   * or because the last message has not arrived in time.
   */
  bool update_control_clock(const rclcpp::Time& time);

  /**
   * @brief Moves the control loop and the other nodes to the current sim time.
   *
   * Sends a /clock message, or only updates the clock of the control loop if the last message was sent less than
   * kClockMessagePeriod ago or is still being published.
   */
  void publish_clock();

  /**
   * @brief Progresses the simulate windows display if not running headless.
   */
  void update_sim_display();

  /**
   * @brief Reset simulation state, applying joint state overrides on top of the restored state.
   *
   * Private because the overrides are assumed to have already been validated (see
   * `validate_joint_state_overrides` / `validate_free_joint_states`) -- a precondition only
   * in-class callers can satisfy, since the validators are private too. Applying unvalidated
   * overrides writes through unresolved (-1) addresses.
   *
   * @note Caller must hold the sim mutex.
   */
  void reset_world_state(bool fill_initial_state, const mujoco_ros2_control_msgs::msg::SimulationState& state_overrides);

  /**
   * @brief Resolves a `header.frame_id` to the body it names: -1 for the world frame (empty
   * string) or for an unknown body.
   *
   * This is the single definition of the frame_id convention; `validate_frame_id` wraps it to
   * turn the unknown-body case into an error message.
   */
  int frame_body_id(const std::string& frame_id) const;

  /**
   * @brief Checks that `frame_id` is empty (world frame) or names a known MuJoCo body.
   *
   * @param field_label Identifies which field ("pose"/"twist") in `error_message` on failure.
   * @return true if valid; false otherwise, with `error_message` set.
   */
  bool validate_frame_id(const std::string& frame_id, const std::string& field_label, std::string& error_message) const;

  /**
   * @brief Returns the id of the free joint driving `body_id`, or -1 if there is none.
   */
  int find_free_joint_id(int body_id) const;

  /**
   * @brief Validates a list of `FreeJointState` entries against the model, without touching
   * `mj_data_`: every entry must name a body driven by a free joint, and both `header.frame_id`s
   * must be empty (world frame) or name a known body.
   *
   * @note Caller must hold the sim mutex.
   * @return true if every entry is valid; false otherwise, with `error_message` set.
   */
  bool validate_free_joint_states(const std::vector<mujoco_ros2_control_msgs::msg::FreeJointState>& free_joints,
                                  std::string& error_message);

  /**
   * @brief Writes free-joint states into `mj_data_->qpos`/`qvel`, resolving each entry's `pose`
   * and `twist` against their own `header.frame_id` -- they may reference different bodies, or
   * vary between world vs. relative frame to another body.
   * Does not refresh snapshots or run forward dynamics; the caller is responsible for both.
   *
   * @note Caller must hold the sim mutex and have validated `free_joints` first.
   */
  void apply_free_joint_states(const std::vector<mujoco_ros2_control_msgs::msg::FreeJointState>& free_joints);

  /**
   * @brief Validates a `JointState` message against the model, without touching `mj_data_`.
   *
   * Every named joint must be a single-DOF (hinge or slide) MuJoCo joint, and `position` /
   * `velocity` must each be empty or the same length as `name`. `effort` is not supported and
   * must be empty.
   *
   * @note Caller must hold the sim mutex.
   * @return true if the message is valid; false otherwise, with `error_message` set.
   */
  bool validate_joint_state_overrides(const sensor_msgs::msg::JointState& joint_state, std::string& error_message);

  /**
   * @brief Writes single-DOF joint states into `mj_data_->qpos`/`qvel`.
   * Does not refresh snapshots or run forward dynamics; the caller is responsible for both.
   *
   * @note Caller must hold the sim mutex and have validated `joint_state` first.
   */
  void apply_joint_state_overrides(const sensor_msgs::msg::JointState& joint_state);

  /**
   * Zero pending_steps_, mark any in-flight step as aborted, and wake a blocked step_simulation_callback.
   * Safe to call when nothing is pending. Takes steps_cv_mutex_, so it must not be called while holding it.
   * @param diverged true to report the abort as a divergence (step_diverged_), false as an interruption
   *                 (steps_interrupted_).
   */
  void abort_pending_steps(bool diverged);

  // Service callbacks
  void reset_world_callback(const std::shared_ptr<mujoco_ros2_control_msgs::srv::ResetWorld::Request> request,
                            std::shared_ptr<mujoco_ros2_control_msgs::srv::ResetWorld::Response> response);
  void set_pause_callback(const std::shared_ptr<mujoco_ros2_control_msgs::srv::SetPause::Request> request,
                          std::shared_ptr<mujoco_ros2_control_msgs::srv::SetPause::Response> response);
  void step_simulation_callback(const std::shared_ptr<mujoco_ros2_control_msgs::srv::StepSimulation::Request> request,
                                std::shared_ptr<mujoco_ros2_control_msgs::srv::StepSimulation::Response> response);
  void
  set_free_joint_state_callback(const std::shared_ptr<mujoco_ros2_control_msgs::srv::SetFreeJointState::Request> request,
                                std::shared_ptr<mujoco_ros2_control_msgs::srv::SetFreeJointState::Response> response);

  rclcpp::Logger get_logger() const
  {
    return logger_;
  }

  // Logger
  rclcpp::Logger logger_ = rclcpp::get_logger("MujocoSimulation");

  // ROS node (owned by the HW interface, used here for services and clock publisher).
  rclcpp::Node::SharedPtr node_;

  // System information
  std::string model_path_;
  std::string mujoco_model_topic_;

  // MuJoCo data pointers, these are the primary containers used by the physics simulation.
  // It is generally not recommended to interact with them directly.
  mjModel* mj_model_{ nullptr };

  // Primary data container for the physics loop. We do not recommend interacting with this
  // directly unless you are sure of what you are doing.
  mjData* mj_data_{ nullptr };

  // Double-buffered snapshot of mj_data_: the physics loop pays for all scene-sized copies,
  // the consumer borrows the result via acquire_data_snapshot() and performs no copy at all.
  // The producer (any writer holding the sim mutex) fills snapshot_write_ outside any shared
  // lock and raises snapshot_ready_; the consumer, when the flag is up, swaps the two pointers
  // under data_exchange_mutex_ and reads snapshot_read_ in place.
  mjData* snapshot_write_{ nullptr };
  mjData* snapshot_read_{ nullptr };
  bool snapshot_ready_{ false };

  // Clock of the control loop, updated together with /clock
  rclcpp::Clock::SharedPtr control_clock_;

  // Holds the physics back until the command for the next control period is staged
  ControlGate control_gate_;

  // Wall time that the physics waits for the control loop before it runs freely, or zero to wait without a limit
  std::chrono::duration<double> control_timeout_{ 0.1 };

  // Control inputs staged by apply_control_data, applied to mj_data_ before each step.
  std::vector<mjtNum> ctrl_staged_;
  std::vector<mjtNum> qfrc_applied_staged_;

  // False until apply_control_data is first called (and cleared on reset), so that initial /
  // reset ctrl values in mj_data_ are not clobbered by stale staging buffers.
  bool control_inputs_staged_{ false };

  // Guards only the snapshot pointer swap and snapshot_ready_ flag.
  // Lock order: sim_mutex_ (if needed) is always taken before this one.
  std::mutex data_exchange_mutex_;

  // Set by acquire_data_snapshot when a consumer takes the snapshot; the physics loop only
  // runs the expensive full refresh when this is set, so refresh bandwidth tracks consumer
  // demand instead of the batch rate. Starts true so the first refresh happens.
  std::atomic<bool> snapshot_refresh_requested_{ true };

  // Guards the staged control inputs (ctrl_staged_, qfrc_applied_staged_,
  // control_inputs_staged_). Separate from data_exchange_mutex_ so that staging commands in
  // write() and applying them before each physics step never queue behind a full mjData copy.
  // Critical sections are all small buffer copies.
  // Lock order: sim_mutex_ (if needed) before this one; never held with data_exchange_mutex_.
  std::mutex control_staging_mutex_;

  // Per-step control state served by copy_control_state. Guarded by its own mutex, separate
  // from data_exchange_mutex_, so the reduced control-state copies never queue behind a full
  // mjData snapshot copy.
  // Lock order: sim_mutex_ (if needed) before this one; never held with data_exchange_mutex_.
  ControlState control_state_;
  std::mutex control_state_mutex_;

  // For rendering
  mjvCamera cam_;
  mjvOption opt_;
  mjvPerturb pert_;

  // Name of the body the viewer camera tracks at startup. Empty leaves the default free camera.
  std::string camera_tracked_body_;

  // Speed scaling parameter. if set to >0 then we ignore the value set in the simulate app and instead
  // attempt to loop at whatever this is set to. If this is <0, then we use the value from the app.
  double sim_speed_factor_{ -1.0 };

  // True when running without a display (no GLFW window)
  bool headless_{ false };

  // Primary simulate object
  std::unique_ptr<mujoco::Simulate> sim_;

  // Threads for rendering physics and the UI simulation
  std::thread physics_thread_;
  std::thread ui_thread_;
  // Distinguishes a programmatic RenderLoop wakeup from the user closing its window.
  std::atomic<bool> explicit_shutdown_requested_{ false };

  // Primary clock publisher for the world
  std::shared_ptr<rclcpp::Publisher<rosgraph_msgs::msg::Clock>> clock_publisher_;
  realtime_tools::RealtimePublisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_realtime_publisher_;
  std::atomic<uint64_t> dropped_clock_messages_{ 0 };
  std::chrono::steady_clock::time_point next_clock_message_{};
  bool clock_message_pending_{ false };
  rcl_time_point_value_t clock_message_time_{ 0 };

  // Mutex used inside simulate.h for protecting model/data, we keep a reference
  // here to protect access to shared data.
  // TODO: It would be far better to put all relevant data into a single container with accessors
  //       in a common location rather than passing around the raw pointer to the mutex, but it would
  //       require more work to pull it out of simulate.h.
  std::recursive_mutex* sim_mutex_{ nullptr };

  // Reset world service
  rclcpp::CallbackGroup::SharedPtr reset_world_cb_group_;
  rclcpp::Service<mujoco_ros2_control_msgs::srv::ResetWorld>::SharedPtr reset_world_service_;

  // Set pause service
  rclcpp::CallbackGroup::SharedPtr set_pause_cb_group_;
  rclcpp::Service<mujoco_ros2_control_msgs::srv::SetPause>::SharedPtr set_pause_service_;

  // Step simulation service
  rclcpp::CallbackGroup::SharedPtr step_simulation_cb_group_;
  rclcpp::Service<mujoco_ros2_control_msgs::srv::StepSimulation>::SharedPtr step_simulation_service_;

  // Set free joint state service (teleport/reset a free-joint object's pose)
  rclcpp::CallbackGroup::SharedPtr set_free_joint_state_cb_group_;
  rclcpp::Service<mujoco_ros2_control_msgs::srv::SetFreeJointState>::SharedPtr set_free_joint_state_service_;

  // Pending steps to execute while paused, and synchronization for blocking callers
  std::atomic<uint32_t> pending_steps_{ 0 };
  // This will be set on an abort and cleared before each paused step
  std::atomic<bool> step_aborted_{ false };
  std::atomic<bool> step_diverged_{ false };
  std::atomic<bool> steps_interrupted_{ false };
  std::atomic<bool> keyboard_step_requested_{ false };
  std::atomic<uint64_t> step_count_{ 0 };
  std::mutex steps_cv_mutex_;
  std::condition_variable steps_cv_;

  // Storage for initial state (used for reset_world)
  std::vector<mjtNum> initial_qpos_;
  std::vector<mjtNum> initial_qvel_;
  std::vector<mjtNum> initial_ctrl_;

  // Callback into the HW interface to perform component-side reset bookkeeping.
  ResetCallback reset_callback_;

  // Callback run immediately before every mj_step(), defaults to nothing.
  PreStepCallback pre_step_callback_{ [](mjData* /*data*/) {} };

  // Step begun by wait_for_control(), and the state from which it was computed
  bool step_started_{ false };
  std::vector<mjtNum> started_step_state_;
  std::vector<mjtNum> current_state_;
};

}  // namespace mujoco_ros2_control
