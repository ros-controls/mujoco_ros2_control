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
#include <hardware_interface/hardware_info.hpp>
#include <rclcpp/rclcpp.hpp>

#include "mujoco_ros2_control/data.hpp"

#include <cassert>
#include <cmath>
#include <random>
#include <stdexcept>
#include <string>

namespace mujoco_ros2_control
{

/**
 * @brief Returns the sensor's component info for the provided sensor name, if it exists.
 */
inline std::optional<hardware_interface::ComponentInfo>
get_sensor_from_info(const hardware_interface::HardwareInfo& hardware_info, const std::string& name)
{
  for (size_t sensor_index = 0; sensor_index < hardware_info.sensors.size(); sensor_index++)
  {
    const auto& sensor = hardware_info.sensors.at(sensor_index);
    if (hardware_info.sensors.at(sensor_index).name == name)
    {
      return sensor;
    }
  }
  return std::nullopt;
}

/**
 * @brief Returns the joint's component info for the provided joint name, if it exists in the ros2_control
 * hardware description.
 */
inline std::optional<hardware_interface::ComponentInfo>
get_joint_from_info(const hardware_interface::HardwareInfo& hardware_info, const std::string& name)
{
  for (const auto& joint : hardware_info.joints)
  {
    if (joint.name == name)
    {
      return joint;
    }
  }
  return std::nullopt;
}

/**
 * @brief Returns the value of a component-level `<param>` (from a sensor's or joint's own ComponentInfo), or
 * a default value if the component has no such parameter set.
 */
inline std::string get_component_parameter_or(const hardware_interface::ComponentInfo& component,
                                              const std::string& key, const std::string& default_value)
{
  if (auto it = component.parameters.find(key); it != component.parameters.end())
  {
    return it->second;
  }
  return default_value;
}

/**
 * @brief Reads the component's `noise_distribution` parameter ("gaussian" (default) or "uniform").
 * A value that is neither (including a typo) logs a warning and is treated as Gaussian; an absent
 * parameter is treated as Gaussian silently.
 */
inline NoiseDistribution get_noise_distribution(const hardware_interface::ComponentInfo& component)
{
  const std::string value = get_component_parameter_or(component, "noise_distribution", "gaussian");
  if (value != "gaussian" && value != "uniform")
  {
    RCLCPP_WARN(rclcpp::get_logger("mujoco_ros2_control"),
                "Only noise distributions of 'gaussian' or 'uniform' are allowed, but you selected '%s'. "
                "Defaulting to 'gaussian'.",
                value.c_str());
  }
  return value == "uniform" ? NoiseDistribution::kUniform : NoiseDistribution::kGaussian;
}

/**
 * @brief Parses the top-level `position_pid_type` hardware parameter. A value that is not "derivative_on_error"
 * or "derivative_on_measurement" logs a warning and is treated as "derivative_on_error".
 * @param value The `position_pid_type` string, resolved via get_hardware_parameter_or()
 * @return true if the parameter is "derivative_on_measurement", false otherwise.
 */
inline bool parse_position_pid_derivative_on_measurement(const std::string& value)
{
  if (value != "derivative_on_error" && value != "derivative_on_measurement")
  {
    RCLCPP_WARN(
        rclcpp::get_logger("mujoco_ros2_control"),
        "Only position_pid_type values of 'derivative_on_error' or 'derivative_on_measurement' are allowed, but you "
        "selected '%s'. Defaulting to 'derivative_on_error'.",
        value.c_str());
  }
  return value == "derivative_on_measurement";
}

/**
 * @brief Reads the sensor's `update_rate` parameter (Hz) and returns the matching refresh period in seconds.
 * @param sensor The ros2_control sensor whose `update_rate` parameter is read.
 * @param default_period Period (s) returned when `update_rate` is absent, or non-numeric/non-positive (which
 * also logs a warning). Typically the MJCF sensor's `interval`; 0 means refresh on every read().
 */
inline double get_sensor_update_period(const hardware_interface::ComponentInfo& sensor, double default_period = 0.0)
{
  if (sensor.parameters.count("update_rate") == 0)
  {
    return default_period;
  }
  const std::string& value = sensor.parameters.at("update_rate");
  double rate = 0.0;
  try
  {
    rate = std::stod(value);
  }
  catch (const std::exception&)
  {
  }
  if (!(rate > 0.0) || !std::isfinite(rate))
  {
    RCLCPP_WARN(rclcpp::get_logger("mujoco_ros2_control"),
                "Sensor '%s' has an invalid update_rate '%s', it must be a positive number in Hz. "
                "Falling back to the MJCF sensor interval, or the simulation rate if unset.",
                sensor.name.c_str(), value.c_str());
    return default_period;
  }
  return 1.0 / rate;
}

/**
 * @brief Logs, at INFO level, the noise distribution and standard deviation configured for each of a
 * sensor's noise-bearing components (e.g. an IMU's `orientation`, `angular_velocity`, and
 * `linear_acceleration` fields), identified by their underlying MJCF sensor names. Called once per sensor
 * from register_sensors() so the console output documents every sensor's active noise configuration.
 */
inline void log_sensor_components_noise(const rclcpp::Logger& logger, NoiseDistribution distribution,
                                        std::initializer_list<std::pair<const std::string&, double>> components)
{
  const char* distribution_name = (distribution == NoiseDistribution::kUniform ? "uniform" : "gaussian");
  for (const auto& [component_name, noise_stddev] : components)
  {
    RCLCPP_INFO(logger, "Sensor component '%s' is using '%s' noise with stddev: %f", component_name.c_str(),
                distribution_name, noise_stddev);
  }
}

/**
 * @brief Sets a flat, row-major 3x3 covariance's diagonal to `stddev * stddev`, leaving off-diagonal terms
 * untouched (0 for a freshly-`resize()`d vector, matching the "independent per-axis noise" assumption).
 */
inline void set_diagonal_covariance(std::vector<double>& covariance, double stddev)
{
  assert(covariance.size() == 9 && "covariance must be a flat 3x3 (9-element) matrix");
  covariance[0] = covariance[4] = covariance[8] = stddev * stddev;
}

namespace detail
{

/**
 * @brief Fills an N-vector with independent zero-mean noise samples of the given standard deviation and
 * shape, constructing the underlying distribution once and drawing all N samples from it.
 *
 * Uniform noise is drawn from `[-stddev*sqrt(3), stddev*sqrt(3)]` (the range of a uniform distribution
 * whose own standard deviation is `stddev`), so switching a sensor's `noise_distribution` doesn't change
 * the magnitude implied by its MJCF `noise` value.
 */
template <int N>
inline Eigen::Matrix<double, N, 1> sample_noise(double stddev, NoiseDistribution distribution, std::mt19937& rng)
{
  Eigen::Matrix<double, N, 1> samples;
  if (distribution == NoiseDistribution::kUniform)
  {
    const double bound = stddev * std::sqrt(3.0);
    std::uniform_real_distribution<double> dist(-bound, bound);
    for (int i = 0; i < N; ++i)
    {
      samples[i] = dist(rng);
    }
  }
  else
  {
    std::normal_distribution<double> dist(0.0, stddev);
    for (int i = 0; i < N; ++i)
    {
      samples[i] = dist(rng);
    }
  }
  return samples;
}

}  // namespace detail

/**
 * @brief Adds zero-mean noise, independently sampled per axis, to a 3D vector in place.
 * No-op if `stddev` is not positive, so a disabled (default) sensor pays no sampling cost.
 */
inline void add_sensor_noise(Eigen::Vector3d& value, double stddev, NoiseDistribution distribution, std::mt19937& rng)
{
  if (stddev <= 0.0)
  {
    return;
  }
  value += detail::sample_noise<3>(stddev, distribution, rng);
}

/**
 * @brief Adds zero-mean noise to a quaternion's coefficients, then renormalizes.
 *
 * This is a small-angle approximation of orientation noise: accurate for the small stddev values noise
 * configuration is expected to use, but not a proper noise model on SO(3) for large values.
 * No-op if `stddev` is not positive.
 */
inline void add_sensor_noise(Eigen::Quaterniond& value, double stddev, NoiseDistribution distribution, std::mt19937& rng)
{
  if (stddev <= 0.0)
  {
    return;
  }
  value.coeffs() += detail::sample_noise<4>(stddev, distribution, rng);
  value.normalize();
}

/**
 * @brief Adds zero-mean noise to a scalar value in place (e.g. a joint's exported HW_IF_VELOCITY state).
 * No-op if `stddev` is not positive.
 */
inline void add_sensor_noise(double& value, double stddev, NoiseDistribution distribution, std::mt19937& rng)
{
  if (stddev <= 0.0)
  {
    return;
  }
  value += detail::sample_noise<1>(stddev, distribution, rng)[0];
}

/**
 * @brief Convenience overloads taking a sensor's bundled NoiseState instead of a separate
 * distribution/rng pair.
 */
inline void add_sensor_noise(Eigen::Vector3d& value, double stddev, NoiseState& noise)
{
  add_sensor_noise(value, stddev, noise.distribution, noise.rng);
}

inline void add_sensor_noise(Eigen::Quaterniond& value, double stddev, NoiseState& noise)
{
  add_sensor_noise(value, stddev, noise.distribution, noise.rng);
}

inline void add_sensor_noise(double& value, double stddev, NoiseState& noise)
{
  add_sensor_noise(value, stddev, noise.distribution, noise.rng);
}

}  // namespace mujoco_ros2_control
