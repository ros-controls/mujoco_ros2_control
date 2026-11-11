/**
 * Copyright (c) 2025, United States Government, as represented by the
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

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include "control_toolbox/pid_ros.hpp"

#include <cmath>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace mujoco_ros2_control
{

/**
 * Maps to MuJoCo actuator types:
 *  - MOTOR for MuJoCo motor actuator
 *  - POSITION for MuJoCo position actuator
 *  - VELOCITY for MuJoCo velocity and integrated-velocity actuators
 *  - CUSTOM  for MuJoCo general actuator or other types
 *  - PLUGIN  for actuators driven by a MuJoCo actuator plugin. The plugin owns the control loop,
 *            so the declared ros2_control command interface is written directly to ctrl.
 *
 * \note the MuJoCo types are as per the MuJoCo documentation:
 * https://mujoco.readthedocs.io/en/latest/XMLreference.html#actuator
 */

enum class ActuatorType
{
  UNKNOWN,
  MOTOR,
  POSITION,
  VELOCITY,
  PASSIVE,
  CUSTOM,
  PLUGIN
};

/**
 * Data structure for each command/state interface.
 */
struct InterfaceData
{
  explicit InterfaceData(const std::string& command_interface) : command_interface_(command_interface)
  {
  }

  std::string command_interface_;
  double command_ = std::numeric_limits<double>::quiet_NaN();
  double state_ = std::numeric_limits<double>::quiet_NaN();

  // this is the "sink" that will be part of the transmission Joint/Actuator handles
  double transmission_passthrough_ = std::numeric_limits<double>::quiet_NaN();
};

/**
 * Wrapper for MuJoCo actuators and relevant ROS HW interface data.
 * @param joint_name Name of the MuJoCo joint handled by the actuator.
 * @param position_interface Data for position command/state interface.
 * @param velocity_interface Data for velocity command/state interface.
 * @param effort_interface Data for effort command/state interface.
 * @param pos_pid Pointer to position PID controller if configured.
 * @param vel_pid Pointer to velocity PID controller if configured.
 * @param actuator_type Type of the MuJoCo actuator.
 * @param mj_joint_type MuJoCo joint type as per mjModel->jnt_type.
 * @param mj_pos_adr MuJoCo position address in mjData->qpos.
 * @param mj_vel_adr MuJoCo velocity address in mjData->qvel.
 * @param mj_actuator_id MuJoCo actuator id as per mjModel->actuator_id.
 * @param is_position_control_enabled Boolean flag indicating if position control is enabled.
 * @param is_position_pid_control_enabled Boolean flag indicating if position PID control is enabled.
 * @param is_velocity_pid_control_enabled Boolean flag indicating if velocity PID control is enabled.
 * @param is_velocity_control_enabled Boolean flag indicating if velocity control is enabled.
 * @param is_effort_control_enabled Boolean flag indicating if effort control is enabled.
 * @param has_pos_pid Boolean flag indicating if a position PID controller is configured.
 * @param has_vel_pid Boolean flag indicating if a velocity PID controller is configured.
 */
struct MuJoCoActuatorData
{
  std::string joint_name = "";
  InterfaceData position_interface{ hardware_interface::HW_IF_POSITION };
  InterfaceData velocity_interface{ hardware_interface::HW_IF_VELOCITY };
  InterfaceData effort_interface{ hardware_interface::HW_IF_EFFORT };
  std::shared_ptr<control_toolbox::PidROS> pos_pid{ nullptr };
  std::shared_ptr<control_toolbox::PidROS> vel_pid{ nullptr };
  ActuatorType actuator_type{ ActuatorType::UNKNOWN };
  int mj_joint_type = -1;
  int mj_pos_adr = -1;
  int mj_vel_adr = -1;
  int mj_actuator_id = -1;

  // Booleans record whether or not we should be writing commands to these interfaces
  // based on if they have been claimed.
  bool is_position_control_enabled{ false };
  bool is_position_pid_control_enabled{ false };
  bool is_velocity_pid_control_enabled{ false };
  bool is_velocity_control_enabled{ false };
  bool is_effort_control_enabled{ false };
  bool has_pos_pid{ false };
  bool has_vel_pid{ false };

  void copy_state_to_transmission()
  {
    position_interface.transmission_passthrough_ = position_interface.state_;
    velocity_interface.transmission_passthrough_ = velocity_interface.state_;
    effort_interface.transmission_passthrough_ = effort_interface.state_;
  }

  void copy_command_from_transmission()
  {
    position_interface.command_ = position_interface.transmission_passthrough_;
    velocity_interface.command_ = velocity_interface.transmission_passthrough_;
    effort_interface.command_ = effort_interface.transmission_passthrough_;
  }

  /// Takes the commands a transmission produced and keeps the actuator's own command where it produced NaN.
  void copy_finite_command_from_transmission()
  {
    for (auto* interface : { &position_interface, &velocity_interface, &effort_interface })
    {
      if (std::isfinite(interface->transmission_passthrough_))
      {
        interface->command_ = interface->transmission_passthrough_;
      }
    }
  }

  /// Sets the passthrough to NaN, i.e. no command from the transmissions until one writes it.
  void clear_transmission()
  {
    position_interface.transmission_passthrough_ = std::numeric_limits<double>::quiet_NaN();
    velocity_interface.transmission_passthrough_ = std::numeric_limits<double>::quiet_NaN();
    effort_interface.transmission_passthrough_ = std::numeric_limits<double>::quiet_NaN();
  }

  void copy_command_to_state()
  {
    position_interface.state_ = position_interface.command_;
    velocity_interface.state_ = velocity_interface.command_;
    effort_interface.state_ = effort_interface.command_;
  }
};

/**
 * Structure for the URDF joint data.
 * @param name Name of the joint.
 * @param position_interface Data for position command/state interface.
 * @param velocity_interface Data for velocity command/state interface.
 * @param effort_interface Data for effort command/state interface.
 * @param command_interfaces Vector of command interface names supported by the joint.
 * @param is_mimic Boolean flag indicating if the joint is a mimic joint.
 * @param mimicked_joint_index Index of the joint being mimicked.
 * @param mimic_multiplier Multiplier for the mimic joint.
 * @param is_position_control_enabled Boolean flag indicating if position control is enabled.
 * @param is_velocity_control_enabled Boolean flag indicating if velocity control is enabled.
 * @param is_effort_control_enabled Boolean flag indicating if effort control is enabled.
 */
struct URDFJointData
{
  std::string name = "";
  InterfaceData position_interface{ hardware_interface::HW_IF_POSITION };
  InterfaceData velocity_interface{ hardware_interface::HW_IF_VELOCITY };
  InterfaceData effort_interface{ hardware_interface::HW_IF_EFFORT };

  std::vector<std::string> command_interfaces = {};

  bool is_mimic{ false };
  long int mimicked_joint_index;
  double mimic_multiplier;

  bool is_position_control_enabled{ false };
  bool is_velocity_control_enabled{ false };
  bool is_effort_control_enabled{ false };

  void copy_state_from_transmission()
  {
    position_interface.state_ = position_interface.transmission_passthrough_;
    velocity_interface.state_ = velocity_interface.transmission_passthrough_;
    effort_interface.state_ = effort_interface.transmission_passthrough_;
  }

  void copy_command_to_transmission()
  {
    position_interface.transmission_passthrough_ = position_interface.command_;
    velocity_interface.transmission_passthrough_ = velocity_interface.command_;
    effort_interface.transmission_passthrough_ = effort_interface.command_;
  }

  /// Passes only the command of the active control mode; the others, and all of them while the joint is not
  /// commanded, go through as NaN.
  void copy_claimed_command_to_transmission()
  {
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    position_interface.transmission_passthrough_ = is_position_control_enabled ? position_interface.command_ : nan;
    velocity_interface.transmission_passthrough_ = is_velocity_control_enabled ? velocity_interface.command_ : nan;
    effort_interface.transmission_passthrough_ = is_effort_control_enabled ? effort_interface.command_ : nan;
  }

  void copy_state_to_command()
  {
    position_interface.command_ = position_interface.state_;
    velocity_interface.command_ = velocity_interface.state_;
    effort_interface.command_ = effort_interface.state_;
  }
};

template <typename T>
struct SensorData
{
  std::string name;
  T data;
  int mj_sensor_index;
};

/**
 * Gates how often a sensor's state interfaces are refreshed, set per ros2_control sensor via the
 * `update_rate` parameter (Hz). Between refreshes the last value (noise included) is held, so e.g. a 20 Hz
 * IMU read by a 200 Hz controller manager changes once every 10 cycles.
 * @param period Seconds between refreshes; 0 (the default, `update_rate` unset) refreshes on every read().
 * @param next_update_time Simulation time at or after which the next refresh is due.
 */
struct SensorUpdateRate
{
  double period = 0.0;
  double next_update_time = -std::numeric_limits<double>::infinity();

  /**
   * @brief Returns whether the sensor should be refreshed at simulation time @p time, and if so schedules
   * the next refresh. Must be called once per read().
   */
  bool is_update_due(double time)
  {
    if (period <= 0.0)
    {
      return true;
    }
    // Absorbs floating point drift from accumulated timesteps (e.g. 10 * 0.005 landing just below 0.05).
    constexpr double kEpsilon = 1e-9;
    if (time + kEpsilon < next_update_time)
    {
      return false;
    }
    // Advance by whole periods so rates that don't divide the loop rate keep their average frequency, but
    // resync instead of bursting if samples were missed (e.g. on the first call or after a long stall).
    next_update_time += period;
    if (next_update_time <= time + kEpsilon)
    {
      next_update_time = time + period;
    }
    return true;
  }
};

/**
 * Selects the shape of the noise sampled by `add_sensor_noise()`. Chosen per ros2_control sensor via the
 * `noise_distribution` parameter ("gaussian" (default) or "uniform"); MJCF's `noise` attribute has no
 * equivalent concept, since MuJoCo only ever means "standard deviation of a zero-mean Gaussian" by it.
 */
enum class NoiseDistribution
{
  kGaussian,
  kUniform,
};

/**
 * Per-sensor noise shape + RNG, shared by every noise-bearing field of a sensor. Bundled together since a
 * sensor's fields are always sampled with the same distribution and draw from the same RNG stream.
 */
struct NoiseState
{
  NoiseDistribution distribution = NoiseDistribution::kGaussian;
  std::mt19937 rng{ std::random_device{}() };
};

/**
 * @param force_noise_stddev Standard deviation (N) of zero-mean Gaussian noise added to `force` on read; taken
 * from the underlying MJCF `<force>` sensor's `noise` attribute (0 by default, which disables it).
 * @param torque_noise_stddev Standard deviation (N*m) of zero-mean Gaussian noise added to `torque` on read;
 * taken from the underlying MJCF `<torque>` sensor's `noise` attribute (0 by default, which disables it).
 * @param noise Shape (ros2_control `noise_distribution` parameter, defaults to Gaussian) and RNG shared by
 * both noise fields above; the RNG is seeded from `std::random_device` (noise is non-deterministic across
 * runs).
 * @param update_rate Refresh-rate gate from the ros2_control `update_rate` parameter; see SensorUpdateRate.
 */
struct FTSensorData
{
  std::string name;
  SensorData<Eigen::Vector3d> force;
  SensorData<Eigen::Vector3d> torque;

  double force_noise_stddev = 0.0;
  double torque_noise_stddev = 0.0;
  NoiseState noise;
  SensorUpdateRate update_rate;
};

/**
 * @param orientation_noise_stddev Standard deviation of zero-mean Gaussian noise added to `orientation` on
 * read; taken from the underlying MJCF `<framequat>` sensor's `noise` attribute (0 by default).
 * @param angular_velocity_noise_stddev Standard deviation (rad/s) of zero-mean Gaussian noise added to
 * `angular_velocity` on read; taken from the underlying MJCF `<gyro>` sensor's `noise` attribute (0 by default).
 * @param linear_acceleration_noise_stddev Standard deviation (m/s^2) of zero-mean Gaussian noise added to
 * `linear_acceleration` on read; taken from the underlying MJCF `<accelerometer>` sensor's `noise` attribute
 * (0 by default).
 * @param noise Shape (ros2_control `noise_distribution` parameter, defaults to Gaussian) and RNG shared by
 * all three noise fields above; the RNG is seeded from `std::random_device` (noise is non-deterministic
 * across runs).
 * @param update_rate Refresh-rate gate from the ros2_control `update_rate` parameter; see SensorUpdateRate.
 */
struct IMUSensorData
{
  std::string name;
  SensorData<Eigen::Quaternion<double>> orientation;
  SensorData<Eigen::Vector3d> angular_velocity;
  SensorData<Eigen::Vector3d> linear_acceleration;

  double orientation_noise_stddev = 0.0;
  double angular_velocity_noise_stddev = 0.0;
  double linear_acceleration_noise_stddev = 0.0;
  NoiseState noise;
  SensorUpdateRate update_rate;

  // Diagonal-only (independent per-axis noise) covariance, derived from the *_noise_stddev fields above at
  // registration time. Left at all-zero (as before noise support existed) when noise is not configured.
  std::vector<double> orientation_covariance;
  std::vector<double> angular_velocity_covariance;
  std::vector<double> linear_acceleration_covariance;
};

/**
 * @param position_noise_stddev Standard deviation (m) of zero-mean Gaussian noise added to `position` on read;
 * taken from the underlying MJCF `<framepos>` sensor's `noise` attribute (0 by default).
 * @param orientation_noise_stddev Standard deviation of zero-mean Gaussian noise added to `orientation` on
 * read; taken from the underlying MJCF `<framequat>` sensor's `noise` attribute (0 by default).
 * @param noise Shape (ros2_control `noise_distribution` parameter, defaults to Gaussian) and RNG shared by
 * both noise fields above; the RNG is seeded from `std::random_device` (noise is non-deterministic across
 * runs).
 * @param update_rate Refresh-rate gate from the ros2_control `update_rate` parameter; see SensorUpdateRate.
 */
struct SitePoseData
{
  std::string name;
  SensorData<Eigen::Vector3d> position;
  SensorData<Eigen::Quaterniond> orientation;

  double position_noise_stddev = 0.0;
  double orientation_noise_stddev = 0.0;
  NoiseState noise;
  SensorUpdateRate update_rate;
};

/**
 * @param magnetic_field_noise_stddev Standard deviation of zero-mean Gaussian noise added to `magnetic_field`
 * on read; taken from the underlying MJCF `<magnetometer>` sensor's `noise` attribute (0 by default).
 * @param noise Shape (ros2_control `noise_distribution` parameter, defaults to Gaussian) and RNG, seeded from
 * `std::random_device` (noise is non-deterministic across runs).
 * @param update_rate Refresh-rate gate from the ros2_control `update_rate` parameter; see SensorUpdateRate.
 */
struct MagnetometerSensorData
{
  std::string name;
  SensorData<Eigen::Vector3d> magnetic_field;

  double magnetic_field_noise_stddev = 0.0;
  NoiseState noise;
  SensorUpdateRate update_rate;
};

}  // namespace mujoco_ros2_control
