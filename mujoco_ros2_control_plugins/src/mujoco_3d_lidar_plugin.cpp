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

#include "mujoco_3d_lidar_plugin.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace mujoco_ros2_control_plugins
{

namespace
{

// Evenly spaced numbers over a specified interval.
void lin_space(float lower, float upper, int n, std::vector<float>& array)
{
  if (static_cast<int>(array.size()) < n)
  {
    array.resize(n);
  }
  float increment = n > 1 ? (upper - lower) / static_cast<float>(n - 1) : 0.0F;
  for (int i = 0; i < n; ++i)
  {
    array[i] = lower;
    lower += increment;
  }
}

void compute_vectors(Lidar3dConfig& lidar)
{
  lidar.vectors.clear();
  lidar.vectors.reserve(lidar.resolution[0] * lidar.resolution[1]);
  std::vector<float> azmuthAngles(lidar.resolution[0]);
  std::vector<float> elevationAngles(lidar.resolution[1]);

  if (lidar.resolution[0] > 1)
  {
    lin_space(static_cast<float>(lidar.azimuth_range[0]), static_cast<float>(lidar.azimuth_range[1]),
              lidar.resolution[0], azmuthAngles);
  }
  else
  {
    azmuthAngles.push_back(0.0);
  }
  if (lidar.resolution[1] > 1)
  {
    lin_space(static_cast<float>(lidar.elevation_range[0]), static_cast<float>(lidar.elevation_range[1]),
              lidar.resolution[1], elevationAngles);
  }
  else
  {
    elevationAngles.push_back(static_cast<float>(lidar.elevation_range[0]));
  }

  for (int32_t e = 0; e < lidar.resolution[1]; ++e)
  {
    for (int32_t a = 0; a < lidar.resolution[0]; ++a)
    {
      geometry_msgs::msg::Vector3 vec;
      vec.x = (std::cos(azmuthAngles[a]) * std::cos(elevationAngles[e]));
      vec.y = (std::sin(azmuthAngles[a]) * std::cos(elevationAngles[e]));
      vec.z = (std::sin(elevationAngles[e]));
      lidar.vectors.push_back(vec);
    }
  }
}

bool is_big_endian(void)
{
  union
  {
    uint32_t i;
    char c[4];
  } bint = { 0x01020304 };

  return bint.c[0] == 1;
}

// Breaks a string into a generic T vector
template <typename T>
void read_vector(std::vector<T>& output, const std::string& input)
{
  std::stringstream ss(input);
  std::string item;
  while (std::getline(ss, item, ' '))
  {
    if (!item.empty())
    {
      output.push_back(static_cast<T>(std::strtod(item.c_str(), nullptr)));
    }
  }
}

// Sets the fields of a cloud in order and returns the point step. Aligned: each field at an offset aligned to its
// size and the point step a multiple of the largest field size; packed: one field after the other, as
// sensor_msgs' addPointField and PointCloud2Modifier do.
uint32_t set_fields(sensor_msgs::msg::PointCloud2& cloud, const std::vector<std::pair<std::string, uint8_t>>& fields,
                    bool aligned)
{
  auto size_of = [](uint8_t datatype) -> uint32_t {
    switch (datatype)
    {
      case sensor_msgs::msg::PointField::INT8:
      case sensor_msgs::msg::PointField::UINT8:
        return 1;
      case sensor_msgs::msg::PointField::INT16:
      case sensor_msgs::msg::PointField::UINT16:
        return 2;
      case sensor_msgs::msg::PointField::FLOAT64:
        return 8;
      default:
        return 4;
    }
  };
  cloud.fields.clear();
  uint32_t offset = 0;
  uint32_t max_size = 1;
  for (const auto& [name, datatype] : fields)
  {
    const uint32_t size = size_of(datatype);
    if (aligned)
    {
      offset = (offset + size - 1) / size * size;
    }
    sensor_msgs::msg::PointField field;
    field.name = name;
    field.offset = offset;
    field.datatype = datatype;
    field.count = 1;
    cloud.fields.push_back(field);
    offset += size;
    max_size = std::max(max_size, size);
  }
  return aligned ? (offset + max_size - 1) / max_size * max_size : offset;
}

// Default profile of the point fields, as set in the point_fields parameter. Each one matches the PointCloud2 of
// a common driver; the fields, time_field and no_return parameters override any of its values.
bool point_fields_profile(const std::string& name, PointFieldsConfig& config)
{
  using sensor_msgs::msg::PointField;
  config = PointFieldsConfig();
  config.profile = name;
  if (name == "xyz")
  {
    return true;
  }
  if (name == "velodyne")
  {
    // velodyne_pointcloud (organize_cloud): time of each point in seconds from the stamp, ring 0 at the bottom,
    // packed fields
    config.fields = { "intensity", "ring", "time" };
    config.packed = true;
    return true;
  }
  if (name == "robosense")
  {
    // rslidar_sdk (XYZIRT): absolute time of each point in seconds, ring 0 at the bottom, packed fields
    config.fields = { "intensity", "ring", "time" };
    config.time_name = "timestamp";
    config.time_datatype = PointField::FLOAT64;
    config.time_absolute = true;
    config.packed = true;
    return true;
  }
  if (name == "ouster")
  {
    // ouster_ros (point_type original, organized): time of each point in nanoseconds from the stamp, ring 0 at
    // the top
    config.fields = { "intensity", "time", "reflectivity", "ring", "ambient", "range" };
    config.time_name = "t";
    config.time_datatype = PointField::UINT32;
    config.time_in_ns = true;
    config.ring_top_down = true;
    return true;
  }
  return false;
}

// PointField datatype of an extra field (the time one is configured)
uint8_t extra_field_datatype(const std::string& field, const PointFieldsConfig& config)
{
  using sensor_msgs::msg::PointField;
  if (field == "intensity")
  {
    return PointField::FLOAT32;
  }
  if (field == "ring" || field == "reflectivity" || field == "ambient")
  {
    return PointField::UINT16;
  }
  if (field == "range")
  {
    return PointField::UINT32;
  }
  return config.time_datatype;
}

// Name of a time datatype, as set in the time_field.type parameter
const char* time_type_name(uint8_t datatype)
{
  switch (datatype)
  {
    case sensor_msgs::msg::PointField::FLOAT64:
      return "float64";
    case sensor_msgs::msg::PointField::UINT32:
      return "uint32";
    default:
      return "float32";
  }
}

}  // namespace

bool Mujoco3dLidarPlugin::init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* /*data*/)
{
  node_ = node;
  lidar_sensors_.clear();

  for (int i = 0; i < model->nsensor; ++i)
  {
    // Skip sensors that aren't mujoco plugins
    if (model->sensor_type[i] != mjtSensor::mjSENS_PLUGIN)
    {
      continue;
    }

    // Check if this plugin sensor is of the lidar plugin type
    int plugin_slot = model->plugin[model->sensor_plugin[i]];
    const mjpPlugin* plugin = mjp_getPluginAtSlot(plugin_slot);
    if (!plugin || std::string(plugin->name) != "mujoco.plugin.lidar")
    {
      continue;
    }

    // Add the sensor to our list, if possible
    if (!register_sensor(model, i))
    {
      return false;
    }
  }

  if (lidar_sensors_.empty())
  {
    RCLCPP_INFO(node_->get_logger(), "No lidar sensors found");
  }

  return true;
}

bool Mujoco3dLidarPlugin::register_sensor(const mjModel* model, int sensor_idx)
{
  const auto sensor_name = mj_id2name(model, mjtObj::mjOBJ_SENSOR, sensor_idx);
  if (!sensor_name)
  {
    RCLCPP_WARN(node_->get_logger(), "Unnamed lidar sensor at index %d, skipping", sensor_idx);
    return true;
  }

  Lidar3dConfig lidar_config;
  lidar_config.name = sensor_name;
  lidar_config.sensor_id = sensor_idx;
  lidar_config.sensor_adr = model->sensor_adr[sensor_idx];

  auto plugin_inst = model->sensor_plugin[sensor_idx];
  lidar_config.plugin_stateadr = model->plugin_stateadr[plugin_inst];

  // Helper function to pull settings out of the plugin directly
  auto get_cfg = [&](const char* key) -> std::string {
    const char* val = mj_getPluginConfig(model, plugin_inst, key);
    return val ? std::string(val) : "";
  };

  // Resolution
  read_vector(lidar_config.resolution, get_cfg("resolution"));
  if (lidar_config.resolution.size() != 2 || lidar_config.resolution[0] <= 0 || lidar_config.resolution[1] <= 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "Invalid resolution for sensor '%s'", sensor_name);
    return false;
  }
  lidar_config.is_3d = lidar_config.resolution[1] > 1;

  // horizontal field of view
  read_vector(lidar_config.azimuth_range, get_cfg("azimuth_range"));

  // vertical field of view
  read_vector(lidar_config.elevation_range, get_cfg("elevation_range"));
  if (lidar_config.elevation_range.size() == 1)
  {
    lidar_config.elevation_range.push_back(lidar_config.elevation_range[0]);
  }
  else if (lidar_config.elevation_range.empty())
  {
    lidar_config.elevation_range = { 0.0, 0.0 };
  }

  // max/min ranges
  std::string max_range_str = get_cfg("max_range");
  lidar_config.range_max = max_range_str.empty() ? 1000.0 : std::atof(max_range_str.c_str());
  std::string min_range_str = get_cfg("min_range");
  lidar_config.range_min = min_range_str.empty() ? 0.0 : std::atof(min_range_str.c_str());
  if (lidar_config.range_max <= lidar_config.range_min)
  {
    RCLCPP_ERROR(node_->get_logger(), "Invalid ranges for sensor '%s'", sensor_name);
    return false;
  }

  // Whether or not is is asynchronous
  std::string async_bool_str = get_cfg("async");
  if (!async_bool_str.empty())
  {
    // Anything non-zero is true
    lidar_config.async = (std::atoi(async_bool_str.c_str()) != 0);
  }

  // Grab the frame name and topic from the node parameters, the frame name will default to the
  // site name in the MJCF if not provided. Topics default to `/scan` and `/points` for 2-D and
  // 3-D scans, respectively.
  // Note that we must prefix our param declarations to ensure nesting works out properly.
  const std::string param_prefix = "mujoco_plugins." + node_->get_sub_namespace() + ".";
  const auto site_name = mj_id2name(model, mjtObj::mjOBJ_SITE, model->sensor_objid[sensor_idx]);
  const std::string frame_name_param = param_prefix + lidar_config.name + ".frame_name";
  if (!node_->has_parameter(frame_name_param))
  {
    node_->declare_parameter(frame_name_param, site_name);
  }
  lidar_config.frame_name = node_->get_parameter(frame_name_param).as_string();

  const std::string lidar_topic_param = param_prefix + lidar_config.name + ".topic";
  if (!node_->has_parameter(lidar_topic_param))
  {
    node_->declare_parameter(lidar_topic_param, lidar_config.is_3d ? "/points" : "/scan");
  }
  lidar_config.lidar_topic = node_->get_parameter(lidar_topic_param).as_string();

  // Setup publishers and messages for the sensor type
  if (lidar_config.is_3d)
  {
    compute_vectors(lidar_config);

    // Fields of each point after x, y and z. point_fields picks a default profile (xyz, velodyne, robosense or
    // ouster, see point_fields_profile), and the other parameters override any of its values:
    //  - fields: the extra fields, in order: intensity (float32), ring (uint16), time, reflectivity (uint16),
    //    ambient (uint16) and range (uint32, millimetres)
    //  - time_field.name / .type (float32, float64 or uint32) / .reference (relative to the stamp or absolute) /
    //    .unit (s or ns): the per point time
    //  - no_return: nan or zero, how the rays without a return are written
    //  - ring_order: bottom_up or top_down, which beam is ring 0
    //  - organized: every ray, one row per ring, or only the rays with a return in a single row
    //  - packing: aligned (each field at an offset aligned to its size) or packed
    const std::string fields_prefix = param_prefix + lidar_config.name + ".";
    auto string_param = [&](const std::string& name, const std::string& default_value) {
      if (!node_->has_parameter(fields_prefix + name))
      {
        node_->declare_parameter(fields_prefix + name, default_value);
      }
      return node_->get_parameter(fields_prefix + name).as_string();
    };

    PointFieldsConfig& point_fields = lidar_config.point_fields;
    const std::string profile = string_param("point_fields", "xyz");
    if (!point_fields_profile(profile, point_fields))
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "Invalid point_fields '%s' for sensor '%s', expected 'xyz', 'velodyne', 'robosense' or 'ouster'",
                   profile.c_str(), sensor_name);
      return false;
    }

    if (!node_->has_parameter(fields_prefix + "fields"))
    {
      node_->declare_parameter(fields_prefix + "fields", point_fields.fields);
    }
    point_fields.fields = node_->get_parameter(fields_prefix + "fields").as_string_array();
    for (size_t f = 0; f < point_fields.fields.size(); ++f)
    {
      const std::string& field = point_fields.fields[f];
      const std::vector<std::string> known = { "intensity", "ring", "time", "reflectivity", "ambient", "range" };
      if (std::find(known.begin(), known.end(), field) == known.end())
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "Invalid field '%s' for sensor '%s', expected intensity, ring, time, reflectivity, ambient or "
                     "range",
                     field.c_str(), sensor_name);
        return false;
      }
      if (std::find(point_fields.fields.begin(), point_fields.fields.begin() + f, field) !=
          point_fields.fields.begin() + f)
      {
        RCLCPP_ERROR(node_->get_logger(), "Field '%s' is listed twice for sensor '%s'", field.c_str(), sensor_name);
        return false;
      }
    }

    using sensor_msgs::msg::PointField;
    point_fields.time_name = string_param("time_field.name", point_fields.time_name);
    const std::string time_type = string_param("time_field.type", time_type_name(point_fields.time_datatype));
    const std::string time_reference =
        string_param("time_field.reference", point_fields.time_absolute ? "absolute" : "relative");
    const std::string time_unit = string_param("time_field.unit", point_fields.time_in_ns ? "ns" : "s");
    const std::string no_return = string_param("no_return", point_fields.zero_no_return ? "zero" : "nan");
    if (time_type == "float32" || time_type == "float64" || time_type == "uint32")
    {
      point_fields.time_datatype = time_type == "float32" ? PointField::FLOAT32 :
                                   time_type == "float64" ? PointField::FLOAT64 :
                                                            PointField::UINT32;
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "Invalid time_field.type '%s' for sensor '%s', expected 'float32', 'float64' or 'uint32'",
                   time_type.c_str(), sensor_name);
      return false;
    }
    if (time_reference != "relative" && time_reference != "absolute")
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "Invalid time_field.reference '%s' for sensor '%s', expected 'relative' or 'absolute'",
                   time_reference.c_str(), sensor_name);
      return false;
    }
    point_fields.time_absolute = time_reference == "absolute";
    if (time_unit != "s" && time_unit != "ns")
    {
      RCLCPP_ERROR(node_->get_logger(), "Invalid time_field.unit '%s' for sensor '%s', expected 's' or 'ns'",
                   time_unit.c_str(), sensor_name);
      return false;
    }
    point_fields.time_in_ns = time_unit == "ns";
    // An absolute time does not fit in a float32 (about 2 min of resolution) or in a uint32
    if (point_fields.time_absolute && point_fields.time_datatype != PointField::FLOAT64)
    {
      RCLCPP_ERROR(node_->get_logger(), "An absolute time_field must be float64 for sensor '%s', not '%s'", sensor_name,
                   time_type.c_str());
      return false;
    }
    if (no_return != "nan" && no_return != "zero")
    {
      RCLCPP_ERROR(node_->get_logger(), "Invalid no_return '%s' for sensor '%s', expected 'nan' or 'zero'",
                   no_return.c_str(), sensor_name);
      return false;
    }
    point_fields.zero_no_return = no_return == "zero";

    const std::string ring_order = string_param("ring_order", point_fields.ring_top_down ? "top_down" : "bottom_up");
    if (ring_order != "bottom_up" && ring_order != "top_down")
    {
      RCLCPP_ERROR(node_->get_logger(), "Invalid ring_order '%s' for sensor '%s', expected 'bottom_up' or 'top_down'",
                   ring_order.c_str(), sensor_name);
      return false;
    }
    point_fields.ring_top_down = ring_order == "top_down";

    if (!node_->has_parameter(fields_prefix + "organized"))
    {
      node_->declare_parameter(fields_prefix + "organized", point_fields.organized);
    }
    point_fields.organized = node_->get_parameter(fields_prefix + "organized").as_bool();

    const std::string packing = string_param("packing", point_fields.packed ? "packed" : "aligned");
    if (packing != "aligned" && packing != "packed")
    {
      RCLCPP_ERROR(node_->get_logger(), "Invalid packing '%s' for sensor '%s', expected 'aligned' or 'packed'",
                   packing.c_str(), sensor_name);
      return false;
    }
    point_fields.packed = packing == "packed";

    // x, y, z, then the extra fields in order
    std::vector<std::pair<std::string, uint8_t>> fields = { { "x", PointField::FLOAT32 },
                                                            { "y", PointField::FLOAT32 },
                                                            { "z", PointField::FLOAT32 } };
    for (const std::string& field : point_fields.fields)
    {
      const std::string name = field == "time" ? point_fields.time_name : field;
      const bool taken = std::any_of(fields.begin(), fields.end(), [&](const auto& f) { return f.first == name; });
      if (name.empty() || taken)
      {
        RCLCPP_ERROR(node_->get_logger(), "Invalid time_field.name '%s' for sensor '%s': empty or already used",
                     name.c_str(), sensor_name);
        return false;
      }
      fields.emplace_back(name, extra_field_datatype(field, point_fields));
    }
    const uint32_t point_step = set_fields(lidar_config.point_cloud_msg, fields, !point_fields.packed);

    // Configure the static parameters of the pointcloud message
    lidar_config.point_cloud_msg.header.frame_id = lidar_config.frame_name;
    // Organized: one row per ring. Otherwise a single row, sized at every scan
    lidar_config.point_cloud_msg.width = point_fields.organized ? lidar_config.resolution[0] : 0;
    lidar_config.point_cloud_msg.height = point_fields.organized ? lidar_config.resolution[1] : 1;
    lidar_config.point_cloud_msg.point_step = point_step;
    lidar_config.point_cloud_msg.is_bigendian = is_big_endian();
    // Rays without a return are NaN, or zeros with no_return "zero"; an unorganized cloud has only returns
    lidar_config.point_cloud_msg.is_dense = point_fields.zero_no_return || !point_fields.organized;
    lidar_config.point_cloud_msg.row_step =
        lidar_config.point_cloud_msg.point_step * lidar_config.point_cloud_msg.width;
    lidar_config.point_cloud_msg.data.resize(lidar_config.point_cloud_msg.row_step *
                                             lidar_config.point_cloud_msg.height);

    lidar_config.pointcloud_pub_raw =
        node_->create_publisher<sensor_msgs::msg::PointCloud2>(lidar_config.lidar_topic, 1);
    lidar_config.pointcloud_pub = std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::PointCloud2>>(
        lidar_config.pointcloud_pub_raw);
  }
  else
  {
    float angle_increment = static_cast<float>(lidar_config.azimuth_range[1] - lidar_config.azimuth_range[0]) /
                            static_cast<float>(lidar_config.resolution[0] - 1);

    // Configure the static parameters of the laserscan message
    lidar_config.laser_scan_msg.header.frame_id = lidar_config.frame_name;

    const std::string rate_str = get_cfg("update_rate");
    const double update_rate = rate_str.empty() ? 1.0 : std::atof(rate_str.c_str());
    lidar_config.laser_scan_msg.scan_time = update_rate > 0.0 ? static_cast<float>(1.0 / update_rate) : 0.0f;
    lidar_config.laser_scan_msg.time_increment = 0.0;

    lidar_config.laser_scan_msg.angle_min = static_cast<float>(lidar_config.azimuth_range[0]);
    lidar_config.laser_scan_msg.angle_max = static_cast<float>(lidar_config.azimuth_range[1]);
    lidar_config.laser_scan_msg.angle_increment = angle_increment;
    lidar_config.laser_scan_msg.range_min = static_cast<float>(lidar_config.range_min);
    lidar_config.laser_scan_msg.range_max = static_cast<float>(lidar_config.range_max);
    lidar_config.laser_scan_msg.ranges.resize(lidar_config.resolution[0] * lidar_config.resolution[1]);
    lidar_config.laser_scan_msg.intensities.resize(0);

    lidar_config.scan_pub_raw = node_->create_publisher<sensor_msgs::msg::LaserScan>(lidar_config.lidar_topic, 1);
    lidar_config.scan_pub =
        std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::LaserScan>>(lidar_config.scan_pub_raw);
  }

  // Note that we have added the sensor
  RCLCPP_INFO(node_->get_logger(), "Adding lidar sensor: '%s', idx: %d", lidar_config.name.c_str(),
              lidar_config.sensor_id);
  RCLCPP_INFO(node_->get_logger(), "         sensor_adr: '%d'", lidar_config.sensor_adr);
  RCLCPP_INFO(node_->get_logger(), "         frame_name: '%s'", lidar_config.frame_name.c_str());
  RCLCPP_INFO(node_->get_logger(), "      azimuth_range: %.4f - %.4f", lidar_config.azimuth_range[0],
              lidar_config.azimuth_range[1]);
  RCLCPP_INFO(node_->get_logger(), "    elevation_range: %.4f - %.4f", lidar_config.elevation_range[0],
              lidar_config.elevation_range[1]);
  RCLCPP_INFO(node_->get_logger(), "         resolution: %d - %d", lidar_config.resolution[0],
              lidar_config.resolution[1]);
  RCLCPP_INFO(node_->get_logger(), "          range_min: %f", lidar_config.range_min);
  RCLCPP_INFO(node_->get_logger(), "          range_max: %f", lidar_config.range_max);
  RCLCPP_INFO(node_->get_logger(), "              topic: %s", lidar_config.lidar_topic.c_str());
  if (lidar_config.is_3d)
  {
    const PointFieldsConfig& point_fields = lidar_config.point_fields;
    std::string field_list = "x y z";
    for (const std::string& field : point_fields.fields)
    {
      field_list += " " + (field == "time" ? point_fields.time_name : field);
    }
    RCLCPP_INFO(node_->get_logger(), "       point_fields: %s (%s)", point_fields.profile.c_str(), field_list.c_str());
    if (std::find(point_fields.fields.begin(), point_fields.fields.end(), "time") != point_fields.fields.end())
    {
      RCLCPP_INFO(node_->get_logger(), "         time_field: %s, %s, %s, %s", point_fields.time_name.c_str(),
                  time_type_name(point_fields.time_datatype), point_fields.time_absolute ? "absolute" : "relative",
                  point_fields.time_in_ns ? "ns" : "s");
    }
    RCLCPP_INFO(node_->get_logger(), "          no_return: %s", point_fields.zero_no_return ? "zero" : "nan");
    RCLCPP_INFO(node_->get_logger(), "         ring_order: %s", point_fields.ring_top_down ? "top_down" : "bottom_up");
    RCLCPP_INFO(node_->get_logger(), "          organized: %d", point_fields.organized);
    RCLCPP_INFO(node_->get_logger(), "            packing: %s", point_fields.packed ? "packed" : "aligned");
  }
  RCLCPP_INFO(node_->get_logger(), "       asynchronous: %d", lidar_config.async);

  lidar_sensors_.push_back(std::move(lidar_config));
  return true;
}

void Mujoco3dLidarPlugin::update_write(const mjModel* /* model */, mjData* data)
{
  for (Lidar3dConfig& lidar : lidar_sensors_)
  {
    // Check for new sensor data, and skip if not yet computed, stale, or otherwise
    // invalid. This will explicitly skip the 0th timepoint, since that is not a valid
    // point for a scan, anyway.
    mjtNum compute_time = data->plugin_state[lidar.plugin_stateadr];
    if (!(compute_time > lidar.last_published_time))
    {
      continue;
    }
    lidar.last_published_time = compute_time;

    // If there is updated data, copy and publish the information
    int32_t sec = static_cast<int32_t>(std::floor(compute_time));
    uint32_t nsec = static_cast<uint32_t>((compute_time - sec) * 1e9);
    rclcpp::Time stamp(sec, nsec, RCL_ROS_TIME);

    const int num_rays = lidar.resolution[0] * lidar.resolution[1];
    const mjtNum* sensordata = data->sensordata + lidar.sensor_adr;

    // For 3d sensors, publish PointCloud messages
    if (lidar.is_3d && static_cast<int>(lidar.vectors.size()) == num_rays)
    {
      const PointFieldsConfig& point_fields = lidar.point_fields;
      const int width = lidar.resolution[0];
      const int height = lidar.resolution[1];
      auto has_return = [&](int r) { return sensordata[r] >= lidar.range_min && sensordata[r] <= lidar.range_max; };
      // Rays are stored by elevation row from the lowest, then azimuth. Ring of a ray, and the rays of the cloud in
      // order: by ring, then azimuth; only the ones with a return if the cloud is not organized
      auto ring_of = [&](int r) { return point_fields.ring_top_down ? height - 1 - r / width : r / width; };
      std::vector<int>& rays = lidar.cloud_rays;
      rays.clear();
      for (int ring = 0; ring < height; ++ring)
      {
        const int row = point_fields.ring_top_down ? height - 1 - ring : ring;
        for (int a = 0; a < width; ++a)
        {
          const int r = row * width + a;
          if (point_fields.organized || has_return(r))
          {
            rays.push_back(r);
          }
        }
      }
      const int num_points = static_cast<int>(rays.size());
      sensor_msgs::msg::PointCloud2& cloud = lidar.point_cloud_msg;
      if (!point_fields.organized)
      {
        cloud.width = static_cast<uint32_t>(num_points);
        cloud.row_step = cloud.point_step * cloud.width;
        cloud.data.resize(cloud.row_step);
      }

      auto fill = [&](const std::string& name, auto value_of) {
        using T = decltype(value_of(0));
        sensor_msgs::PointCloud2Iterator<T> it(cloud, name);
        for (int k = 0; k < num_points; ++k, ++it)
        {
          *it = value_of(rays[k]);
        }
      };
      const float no_return = point_fields.zero_no_return ? 0.0f : std::numeric_limits<float>::quiet_NaN();
      auto coordinate = [&](int r, double component) {
        return has_return(r) ? static_cast<float>(component * sensordata[r]) : no_return;
      };
      fill("x", [&](int r) { return coordinate(r, lidar.vectors[r].x); });
      fill("y", [&](int r) { return coordinate(r, lidar.vectors[r].y); });
      fill("z", [&](int r) { return coordinate(r, lidar.vectors[r].z); });

      // Extra fields. The whole scan is cast at once, so every point is taken at the time of the scan: a relative
      // time is zero, an absolute one is the stamp.
      const double point_time =
          (point_fields.time_absolute ? compute_time : 0.0) * (point_fields.time_in_ns ? 1e9 : 1.0);
      for (const std::string& field : point_fields.fields)
      {
        if (field == "intensity")
        {
          fill(field, [&](int r) { return has_return(r) ? 1.0f : 0.0f; });
        }
        else if (field == "ring")
        {
          fill(field, [&](int r) { return static_cast<uint16_t>(ring_of(r)); });
        }
        else if (field == "reflectivity" || field == "ambient")
        {
          fill(field, [](int) { return static_cast<uint16_t>(0); });
        }
        else if (field == "range")
        {
          fill(field, [&](int r) {
            return has_return(r) ? static_cast<uint32_t>(std::llround(sensordata[r] * 1000.0)) : uint32_t{ 0 };
          });
        }
        else if (point_fields.time_datatype == sensor_msgs::msg::PointField::FLOAT64)
        {
          fill(point_fields.time_name, [&](int) { return point_time; });
        }
        else if (point_fields.time_datatype == sensor_msgs::msg::PointField::FLOAT32)
        {
          fill(point_fields.time_name, [&](int) { return static_cast<float>(point_time); });
        }
        else
        {
          fill(point_fields.time_name, [&](int) { return static_cast<uint32_t>(std::llround(point_time)); });
        }
      }

      lidar.point_cloud_msg.header.stamp = stamp;
#if REALTIME_TOOLS_VERSION_MAJOR > 2
      lidar.pointcloud_pub->try_publish(lidar.point_cloud_msg);
#else
      lidar.pointcloud_pub->tryPublish(lidar.point_cloud_msg);
#endif
    }
    // For 2-D sensors, publish LaserScans
    else if (!lidar.is_3d)
    {
      for (int i = 0; i < num_rays; ++i)
      {
        const float dist = static_cast<float>(sensordata[i]);
        lidar.laser_scan_msg.ranges[i] =
            (dist >= lidar.range_min && dist <= lidar.range_max) ? dist : std::numeric_limits<float>::infinity();
      }

      lidar.laser_scan_msg.header.stamp = stamp;
#if REALTIME_TOOLS_VERSION_MAJOR > 2
      lidar.scan_pub->try_publish(lidar.laser_scan_msg);
#else
      lidar.scan_pub->tryPublish(lidar.laser_scan_msg);
#endif
    }
  }
}

void Mujoco3dLidarPlugin::cleanup()
{
  lidar_sensors_.clear();
}

}  // namespace mujoco_ros2_control_plugins

// Export the plugin
PLUGINLIB_EXPORT_CLASS(mujoco_ros2_control_plugins::Mujoco3dLidarPlugin,
                       mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
