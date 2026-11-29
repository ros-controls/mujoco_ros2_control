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

#include <vector>

#include <mujoco/mujoco.h>

#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp>

namespace mujoco_ros2_control_plugins
{

/**
 * @brief Fields of each point of a 3D sensor, after x, y and z (float32).
 *
 * Set by the point_fields, fields, time_field and no_return parameters; point_fields selects a default profile
 * (xyz, velodyne, robosense or ouster) that the other parameters override.
 */
struct PointFieldsConfig
{
  // Profile the defaults come from, for logging
  std::string profile{ "xyz" };
  // Extra fields in the order they are written: intensity, ring, time, reflectivity, ambient, range
  std::vector<std::string> fields;
  // Per point time: name, PointField datatype (FLOAT32, FLOAT64 or UINT32), absolute (seconds since the epoch of
  // the stamp clock) or relative to the stamp, and unit (seconds or nanoseconds)
  std::string time_name{ "time" };
  uint8_t time_datatype{ sensor_msgs::msg::PointField::FLOAT32 };
  bool time_absolute{ false };
  bool time_in_ns{ false };
  // Rays without a return: (0, 0, 0) instead of NaN
  bool zero_no_return{ false };
  // ring 0 is the top beam instead of the bottom one; the rows of an organized cloud follow ring
  bool ring_top_down{ false };
  // Organized cloud (one row per ring, every ray) or a single row with only the rays that have a return
  bool organized{ true };
  // Fields packed one after the other instead of at offsets aligned to their size
  bool packed{ false };
};

/**
 * @brief Data container for lidar sensor information.
 */
struct Lidar3dConfig
{
  std::string name;
  int sensor_id;
  int sensor_adr;
  int plugin_stateadr;
  std::string frame_name;
  std::vector<int> resolution;
  std::vector<double> azimuth_range;
  std::vector<double> elevation_range;
  std::vector<geometry_msgs::msg::Vector3> vectors;
  double range_min;
  double range_max;
  bool is_3d;

  // Whether or not the underlying extension is async
  bool async{ false };

  // For message publishing
  std::string lidar_topic;

  // Fields of each point of 3D sensors
  PointFieldsConfig point_fields;
  // Rays of the cloud being published, in order (reused between scans)
  std::vector<int> cloud_rays;

  // Tracking the last update and compute time from the plugin
  mjtNum last_compute_time{ 0.0 };
  mjtNum last_published_time{ 0.0 };

  sensor_msgs::msg::LaserScan laser_scan_msg;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_raw;
  std::unique_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::LaserScan>> scan_pub;

  sensor_msgs::msg::PointCloud2 point_cloud_msg;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_pub_raw;
  std::unique_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::PointCloud2>> pointcloud_pub;
};

/**
 * @brief Plugin wrapper of the included 3D Lidar MuJoCo extension.
 *
 * Will convert 3d_lidar sensor data from the physics simulation into the appropriate
 * message and publish to the configured topic. Supports both 2-D and 3-D lidar
 * sensor configs, and will publish either LaserScan or PointCloud messages according
 * to the sensor type.
 */
class Mujoco3dLidarPlugin : public MuJoCoROS2ControlPluginBase
{
public:
  /**
   * @brief Initializes a new MujocoLidar wrapper object for 3d lidar sensors.
   *
   * @param node Will be used to construct laserscan publishers
   * @param model MuJoCo model for the simulation
   * @param data MuJoCo data for the simulation
   */
  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* data) override;

  /**
   * @brief Callback to update the plugin's data.
   *
   * Iterates over each lidar sensor and checks if new data is available. If not, this does
   * nothing. If so, this will copy the sensor data into a relevant message type and
   * publish it.
   */
  void update_write(const mjModel* model, mjData* data) override;

  /**
   * @brief Destructs the plugin and all relevant data.
   */
  void cleanup() override;

private:
  /**
   * @brief Builds a Lidar3dConfig for a `mujoco.plugin.lidar` sensor and adds it to lidar_sensors_.
   *
   * Assumes the caller (init()) has already verified the sensor at @p sensor_idx is a
   * `mujoco.plugin.lidar` sensor. Unnamed sensors are skipped (a warning is logged) without
   * being added to lidar_sensors_, but this still returns true — false is reserved for actual
   * registration failures.
   *
   * @param model MuJoCo model for the simulation
   * @param sensor_idx Index of the sensor to register, in the MuJoCo model's sensor array
   * @return true if the sensor was skipped or registered successfully, false if registration failed
   */
  bool register_sensor(const mjModel* model, int sensor_idx);

  rclcpp::Node::SharedPtr node_;

  // Containers for lidar data and ROS constructs
  std::vector<Lidar3dConfig> lidar_sensors_;
};

}  // namespace mujoco_ros2_control_plugins
