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

#include "mujoco_ros2_control/mujoco_system_interface.hpp"
#include "mujoco_ros2_control/utils.hpp"

#include <fmt/compile.h>
#include <fmt/ranges.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <new>
#include <regex>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>

#include <tinyxml2.h>
#include <unordered_map>

#if !ROS_DISTRO_HUMBLE
#include <hardware_interface/helpers.hpp>
#endif
#include <rclcpp/version.h>
#include <hardware_interface/lexical_casts.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/rclcpp.hpp>

#include "control_toolbox/pid.hpp"

using namespace std::chrono_literals;

namespace
{
bool is_mimic_joint(const std::string& joint_name, const hardware_interface::HardwareInfo& hardware_info)
{
  for (const auto& joint : hardware_info.joints)
  {
    if (joint.parameters.find("mimic") != joint.parameters.end() && joint.name == joint_name)
    {
      return true;
    }
  }
  return false;
}

/**
 * Returns the largest MJCF `interval` period (s) among a ros2_control sensor's underlying MJCF sensors, so the
 * slowest component (e.g. of an IMU's quat/gyro/accel) sets the refresh rate. Returns 0 when none set an
 * interval, or when this MuJoCo predates sensor intervals.
 */
double get_mjcf_sensor_interval(const mjModel* model, std::initializer_list<int> sensor_ids)
{
  double period = 0.0;
// ponytail: guarded at the first release known to have sensor_interval; lower it if an older one has it.
#if mjVERSION_HEADER >= 3012000
  for (const int id : sensor_ids)
  {
    period = std::max(period, static_cast<double>(model->sensor_interval[2 * id]));
  }
#else
  (void)model;
  (void)sensor_ids;
#endif
  return period;
}

}  // namespace
namespace mujoco_ros2_control
{
template <typename T>
void add_items(std::vector<T>& vector, const std::vector<T>& items)
{
#if ROS_DISTRO_HUMBLE
  for (const auto& item : items)
  {
    if (std::find(vector.begin(), vector.end(), item) == vector.end())
    {
      vector.push_back(item);
    }
  }
#else
  for (const auto& item : items)
  {
    ros2_control::add_item(vector, item);
  }
#endif
}

ActuatorType getActuatorType(const mjModel* mj_model, int mujoco_actuator_id)
{
  // Returns the MuJoCo actuator type based on the compiled actuator settings.
  ActuatorType actuator_type = ActuatorType::UNKNOWN;

  // If it's a plugin then we don't worry about the parameters and use it directly.
  if (mj_model->actuator_plugin[mujoco_actuator_id] != -1)
  {
    return ActuatorType::PLUGIN;
  }

  const int dyntype = mj_model->actuator_dyntype[mujoco_actuator_id];
  const int gaintype = mj_model->actuator_gaintype[mujoco_actuator_id];
  const int biastype = mj_model->actuator_biastype[mujoco_actuator_id];
  const mjtNum* gainprm = mj_model->actuator_gainprm + mujoco_actuator_id * mjNGAIN;
  const mjtNum* biasprm = mj_model->actuator_biasprm + mujoco_actuator_id * mjNBIAS;

  // MuJoCo compiles an intvelocity shortcut into a fixed-gain, affine-bias actuator whose control is integrated into
  // a position setpoint. Although its feedback terms resemble a position actuator, ctrl has velocity semantics.
  if (dyntype == mjDYN_INTEGRATOR && gaintype == mjGAIN_FIXED && biastype == mjBIAS_AFFINE && biasprm[0] == 0 &&
      biasprm[1] == -gainprm[0])
  {
    actuator_type = ActuatorType::VELOCITY;
  }
  else if (biastype == mjBIAS_NONE)
  {
    actuator_type = ActuatorType::MOTOR;
  }
  else if (biastype == mjBIAS_AFFINE && biasprm[1] != 0)
  {
    actuator_type = ActuatorType::POSITION;
  }
  else if (biastype == mjBIAS_AFFINE && biasprm[1] == 0 && biasprm[2] != 0)
  {
    actuator_type = ActuatorType::VELOCITY;
  }
  else
  {
    // If none of the standard bias patterns match, classify as a custom actuator
    actuator_type = ActuatorType::CUSTOM;
  }

  return actuator_type;
}

/**
 * @brief Get the MuJoCo actuator ID based on a name. First this method looks for a joint that matches the passed name,
 * and finds the actuator attached to it. If this doesn't exist, it will then look for the actuator with the passed name.
 * @param actuator_name The name of the actuator.
 * @param mj_model Pointer to the MuJoCo model.
 * @return The actuator ID if found, otherwise -1.
 */
int get_actuator_id(const std::string& actuator_name, const mjModel* mj_model)
{
  // First interpret the name as a JOINT and look for an actuator that drives it.
  const int joint_id = mj_name2id(mj_model, mjtObj::mjOBJ_JOINT, actuator_name.c_str());
  if (joint_id != -1)
  {
    for (int i = 0; i < mj_model->nu; ++i)
    {
      if (mj_model->actuator_trntype[i] == mjTRN_JOINT && mj_model->actuator_trnid[2 * i] == joint_id)
      {
        return i;
      }
    }
  }

  // Otherwise interpret the name directly as an actuator name.
  const int actuator_id = mj_name2id(mj_model, mjtObj::mjOBJ_ACTUATOR, actuator_name.c_str());
  RCLCPP_WARN_EXPRESSION(rclcpp::get_logger("MujocoSystemInterface"), actuator_id == -1,
                         "Failed to find the actuator : '%s' in the MuJoCo model", actuator_name.c_str());
  return actuator_id;
}

/**
 * @brief Whether a transmission only reads this actuator, which is commanded from elsewhere (ActuatorInfo::read_only).
 * Always false on Humble, whose ros2_control doesn't have the attribute.
 */
bool is_read_only([[maybe_unused]] const hardware_interface::ActuatorInfo& actuator)
{
#if ROS_DISTRO_HUMBLE
  return false;
#else
  return actuator.read_only;
#endif
}

/**
 * @brief Get the corresponding actuator names for a given joint name used in the transmissions.
 * @param joint_name The name of the joint.
 * @param hardware_info The hardware information containing transmissions.
 * @param mj_model Pointer to the MuJoCo model.
 * @return The corresponding actuator names if found, otherwise returns the joint name.
 */
std::vector<std::string> get_joint_actuator_names(const std::string& joint_name,
                                                  const hardware_interface::HardwareInfo& hardware_info,
                                                  const mjModel* mj_model)
{
  for (const auto& transmission : hardware_info.transmissions)
  {
    for (const auto& joint : transmission.joints)
    {
      if (joint.name == joint_name)
      {
        // Same-named actuator: values still flow through the transmission (see
        // for_each_matched_joint_actuator() below), only the control mode is set here.
        if (get_actuator_id(joint_name, mj_model) != -1)
        {
          RCLCPP_INFO(rclcpp::get_logger("MujocoSystemInterface"), "Joint '%s' is driven by transmission '%s'",
                      joint_name.c_str(), transmission.name.c_str());
          return { joint_name };
        }
        // Otherwise the joint is driven through the transmission: it maps to the transmission's actuators, except
        // the read_only ones, which the transmission only reads and which are commanded from elsewhere
        std::vector<std::string> actuator_names;
        for (const auto& actuator : transmission.actuators)
        {
          if (!is_read_only(actuator))
          {
            actuator_names.push_back(actuator.name);
          }
        }
        RCLCPP_INFO(rclcpp::get_logger("MujocoSystemInterface"), "%s",
                    fmt::format("Found transmission for joint '{}', mapping to actuators : [{}]", joint_name,
                                fmt::join(actuator_names, ","))
                        .c_str());
        if (!actuator_names.empty())
        {
          return actuator_names;
        }
        RCLCPP_WARN(rclcpp::get_logger("MujocoSystemInterface"),
                    "No matching transmission actuator found for joint '%s'. Using joint name as actuator name.",
                    joint_name.c_str());
      }
    }
  }
  // No transmission covers this joint: fall back to a direct name match (joint name == actuator name).
  return { joint_name };
}

/**
 * @brief Orders available interfaces based on a desired order.
 *
 * This function takes a list of available interfaces and a desired order,
 * returning a new list where the interfaces are arranged according to the
 * desired order. Any interfaces not specified in the desired order are appended
 * at the end in their original order.
 *
 * @param available_interfaces A vector of available interface names.
 * @param desired_order A vector specifying the desired order of interface names.
 * @return A vector of interface names ordered according to the desired order.
 */
std::vector<std::string> get_interfaces_in_order(const std::vector<std::string>& available_interfaces,
                                                 const std::vector<std::string>& desired_order)
{
  std::vector<std::string> ordered_interfaces;
  for (const auto& interface : desired_order)
  {
    if (std::find(available_interfaces.begin(), available_interfaces.end(), interface) != available_interfaces.end())
    {
      ordered_interfaces.push_back(interface);
    }
  }
  mujoco_ros2_control::add_items(ordered_interfaces, available_interfaces);
  return ordered_interfaces;
}

/**
 * @brief Disables every control mode of the actuator, then enables the one matching interface_type, if any.
 * Position and velocity go through the actuator's PID when it has one.
 */
void set_actuator_control_mode(MuJoCoActuatorData& actuator, const std::string& interface_type)
{
  actuator.is_position_control_enabled = false;
  actuator.is_velocity_control_enabled = false;
  actuator.is_effort_control_enabled = false;
  actuator.is_position_pid_control_enabled = false;
  actuator.is_velocity_pid_control_enabled = false;

  if (interface_type == hardware_interface::HW_IF_POSITION)
  {
    actuator.is_position_control_enabled = (actuator.pos_pid == nullptr);
    actuator.is_position_pid_control_enabled = (actuator.pos_pid != nullptr);
  }
  else if (interface_type == hardware_interface::HW_IF_VELOCITY)
  {
    actuator.is_velocity_control_enabled = (actuator.vel_pid == nullptr);
    actuator.is_velocity_pid_control_enabled = (actuator.vel_pid != nullptr);
  }
  else if (interface_type == hardware_interface::HW_IF_EFFORT || interface_type == hardware_interface::HW_IF_TORQUE ||
           interface_type == hardware_interface::HW_IF_FORCE)
  {
    actuator.is_effort_control_enabled = true;
  }
}

MujocoSystemInterface::MujocoSystemInterface() = default;

MujocoSystemInterface::~MujocoSystemInterface()
{
  // We don't know what plugins are doing with the mj_data pointer, so be
  // sure to kill callback so that nothing can access it on destruction.
  if (simulation_)
  {
    simulation_->set_pre_step_callback(nullptr);
  }

  // Stop plugins
  for (auto& plugin : plugin_instances_)
  {
    if (plugin)
    {
      plugin->cleanup();
    }
  }
  plugin_instances_.clear();
  transmission_instances_.clear();

  // Stop the executor
  if (executor_)
  {
    executor_->cancel();
  }
  if (executor_thread_.joinable())
  {
    executor_thread_.join();
  }
  if (mj_data_control_)
  {
    mj_deleteData(mj_data_control_);
  }
  if (mj_data_read_)
  {
    mj_deleteData(mj_data_read_);
  }

  // Tear down the actual simulation
  simulation_.reset();
}

hardware_interface::CallbackReturn
// after humble switches from HardwareInfo to HardwareComponentInterfaceParams. This keeps it backwards compatible
// between the two distros
#if ROS_DISTRO_HUMBLE
MujocoSystemInterface::on_init(const hardware_interface::HardwareInfo& params)
#else
MujocoSystemInterface::on_init(const hardware_interface::HardwareComponentInterfaceParams& params)
#endif
{
  if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Construct and start the ROS node spinning
  /// The PIDs config file
  // Read from the URDF only: the node does not exist yet, and this file is what seeds its parameters.
  const auto pids_config_file =
      get_hardware_info().hardware_parameters.count("pids_config_file") ?
          std::optional<std::string>(get_hardware_info().hardware_parameters.at("pids_config_file")) :
          std::nullopt;
  rclcpp::NodeOptions node_options;
  node_options.append_parameter_override("use_sim_time", rclcpp::ParameterValue(true));
  node_options.automatically_declare_parameters_from_overrides(true);
  node_options.allow_undeclared_parameters(true);
  if (pids_config_file.has_value())
  {
    std::string pids_config_file_path = pids_config_file.value();
    // trim the trailing and leading whitespaces
    pids_config_file_path.erase(0, pids_config_file_path.find_first_not_of(" \t\n\r\f\v"));
    pids_config_file_path.erase(pids_config_file_path.find_last_not_of(" \t\n\r\f\v") + 1);

    // Check if the file exists
    const std::filesystem::path path_to_file(pids_config_file_path);
    if (!std::filesystem::exists(path_to_file))
    {
      RCLCPP_FATAL(get_logger(), "PID config file '%s' does not exist!", pids_config_file->c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    RCLCPP_INFO(get_logger(), "Loading PID config from file: '%s'", pids_config_file.value().c_str());
    auto node_options_arguments = node_options.arguments();
    node_options_arguments.push_back(RCL_ROS_ARGS_FLAG);
    node_options_arguments.push_back(RCL_PARAM_FILE_FLAG);
    node_options_arguments.push_back(pids_config_file.value());
    node_options.arguments(node_options_arguments);
  }
  RCLCPP_INFO(get_logger(), "Constructing node and executor...");
  executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>();
  mujoco_node_ = std::make_shared<rclcpp::Node>("mujoco_ros2_control_node", node_options);
  executor_->add_node(mujoco_node_);
  executor_thread_ = std::thread([this]() { executor_->spin(); });
  RCLCPP_INFO(get_logger(), "Executor thread started.");

  // Load the model path from hardware parameters
  const auto model_path_maybe = get_hardware_parameter("mujoco_model");
  std::string model_path;
  if (!model_path_maybe.has_value())
  {
    RCLCPP_INFO(get_logger(), "Parameter 'mujoco_model' not found in URDF.");
    model_path.clear();
  }
  else
  {
    model_path = model_path_maybe.value();
    // trim the trailing and leading whitespaces
    model_path.erase(0, model_path.find_first_not_of(" \t\n\r\f\v"));
    model_path.erase(model_path.find_last_not_of(" \t\n\r\f\v") + 1);
    const std::filesystem::path path_to_file(model_path);
    if (!std::filesystem::exists(path_to_file))
    {
      RCLCPP_FATAL(get_logger(), "MuJoCo model file '%s' does not exist!", model_path.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    RCLCPP_INFO(get_logger(), "Loading 'mujoco_model' from: '%s'", model_path.c_str());
  }

  // Pull the initial speed factor from the hardware parameters, if present
  const double sim_speed_factor = std::stod(get_hardware_parameter("sim_speed_factor").value_or("-1"));

  // Check for headless mode
  const bool headless = hardware_interface::parse_bool(get_hardware_parameter("headless").value_or("false"));

  export_transmission_actuators_ =
      hardware_interface::parse_bool(get_hardware_parameter_or("export_transmission_actuators", "false"));

  const std::string mujoco_model_topic = get_hardware_parameter_or("mujoco_model_topic", "/mujoco_robot_description");

  // Construct the simulation wrapper with the loaded parameters.
  simulation_ = std::make_unique<MujocoSimulation>();
  if (!simulation_->initialize(get_node(), model_path, mujoco_model_topic, sim_speed_factor, headless))
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Time publisher will be pushed from the simulation wrapper.
  RCLCPP_INFO(get_logger(), "Constructing publishers.");
  actuator_state_publisher_ =
      get_node()->create_publisher<sensor_msgs::msg::JointState>("/mujoco_actuators_states", 100);
  actuator_state_realtime_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(actuator_state_publisher_);

  // We explicitly check to make sure that all joints have names, otherwise stuff down the line won't work
  int num_joints_without_name = 0;
  for (int i = 0; i < simulation_->model()->njnt; ++i)
  {
    const char* joint_name = mj_id2name(simulation_->model(), mjtObj::mjOBJ_JOINT, i);
    const int joint_type = simulation_->model()->jnt_type[i];
    if (!joint_name && joint_type != mjJNT_FREE)
    {
      num_joints_without_name++;
    }
  }
  if (num_joints_without_name)
  {
    RCLCPP_FATAL(get_logger(), "%d joints in the mjcf don't have names. All non-free joints must have names.",
                 num_joints_without_name);
    return hardware_interface::CallbackReturn::FAILURE;
  }

  // Register all MuJoCo actuators
  RCLCPP_INFO(get_logger(), "Registering actuators.");
  if (!register_mujoco_actuators())
  {
    RCLCPP_FATAL(get_logger(), "Failed to register MuJoCo actuators, exiting...");
    return hardware_interface::CallbackReturn::FAILURE;
  }

  // Check for free joint
  std::string odom_free_joint_name = get_hardware_parameter_or("odom_free_joint_name", "floating_base_joint");
  for (int i = 0; i < simulation_->model()->njnt; ++i)
  {
    const char* joint_name = mj_id2name(simulation_->model(), mjtObj::mjOBJ_JOINT, i);

    if (joint_name && (odom_free_joint_name == joint_name))
    {
      if (simulation_->model()->jnt_type[i] == mjJNT_FREE)
      {
        free_joint_id_ = i;
        free_joint_qpos_adr_ = simulation_->model()->jnt_qposadr[i];
        free_joint_qvel_adr_ = simulation_->model()->jnt_dofadr[i];
      }
      else
      {
        RCLCPP_FATAL(get_logger(),
                     "Unable to use joint '%s' to publish the floating base state since it is not a free joint.",
                     odom_free_joint_name.c_str());
        return hardware_interface::CallbackReturn::FAILURE;
      }
    }
  }

  if (free_joint_id_ != -1)
  {
    // Odometry publisher
    std::string odom_topic_name = get_hardware_parameter_or("odom_topic", "/simulator/floating_base_state");
    floating_base_publisher_ = get_node()->create_publisher<nav_msgs::msg::Odometry>(odom_topic_name, 100);
    floating_base_realtime_publisher_ =
        std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(floating_base_publisher_);

    floating_base_msg_.header.frame_id = "odom";  // TODO: Make configurable
    // Set child frame as the root link of the robot as the body attached to the free joint
    floating_base_msg_.child_frame_id = std::string(
        mj_id2name(simulation_->model(), mjtObj::mjOBJ_BODY, simulation_->model()->jnt_bodyid[free_joint_id_]));

    RCLCPP_INFO(
        get_logger(),
        "Publishing floating base odometry using the free joint : '%s' attached to the body '%s' on topic: '%s'",
        mj_id2name(simulation_->model(), mjtObj::mjOBJ_JOINT, free_joint_id_),
        floating_base_msg_.child_frame_id.c_str(), odom_topic_name.c_str());
  }

  // Pull joint and sensor information
  RCLCPP_INFO(get_logger(), "Registering joints and sensors.");
  register_urdf_joints(get_hardware_info());
  register_sensors(get_hardware_info());
  if (!register_transmissions(get_hardware_info()))
  {
    RCLCPP_FATAL(get_logger(), "Failed to register transmissions, exiting...");
    return hardware_interface::CallbackReturn::FAILURE;
  }
  initialize_initial_positions(get_hardware_info());
  set_initial_pose();

#if !ROS_DISTRO_HUMBLE
  // Build the owned handles now that the joint/sensor doubles have their initial values.
  build_interface_handles();
#endif

  // Store initial state for reset_world service
  simulation_->capture_initial_state();

  // This CB will be triggered by the MujocoSimulation after resettting the sim and qpos/qvel/ctrl have been restored.
  simulation_->set_reset_callback([this](bool fill_initial_state) { this->reset_simulation_state(fill_initial_state); });

#if !ROS_DISTRO_HUMBLE
  // Verify the update rate
  const mjtNum desired_timestep = 1.0 / static_cast<double>(get_hardware_info().rw_rate);
  const bool under_sampled = simulation_->model()->opt.timestep > desired_timestep;
  RCLCPP_WARN_EXPRESSION(
      get_logger(), under_sampled,
      "MuJoCo simulator frequency %lu Hz (timestep %.6f sec) is smaller than the controller manager's update rate %lu "
      "Hz. The simulation may be under-sampled and this means that there will be some discrepancies in the rate at "
      "which controllers update cycles run. Either increase the MuJoCo timestep or decrease the controller manager's "
      "update rate.",
      static_cast<unsigned long>(1.0 / simulation_->model()->opt.timestep), simulation_->model()->opt.timestep,
      static_cast<unsigned long>(get_hardware_info().rw_rate));
#endif

  // Start the physics thread.
  simulation_->start_physics_thread();

  actuator_state_msg_.name.clear();
  for (const auto& actuator : mujoco_actuator_data_)
  {
    actuator_state_msg_.name.push_back(actuator.joint_name);
  }

  // Load MuJoCo ROS2 Control plugins
  this->load_mujoco_plugins();

  // Seed the control state before the component is activated.
  // This prevents issues with unallocated memory the event of read() before write().
  simulation_->copy_control_state(control_state_);

  RCLCPP_INFO(get_logger(), "on_init complete.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<MujocoSystemInterface::InterfaceBinding> MujocoSystemInterface::collect_state_interface_bindings()
{
  std::vector<InterfaceBinding> bindings;

  // Joint state interfaces
  for (auto& joint : urdf_joint_data_)
  {
    // Add state interfaces for joint hardware.
    if (auto it = joint_hw_info_.find(joint.name); it != joint_hw_info_.end())
    {
      for (const auto& state_if : it->second.state_interfaces)
      {
        if (state_if.name == hardware_interface::HW_IF_POSITION)
        {
          bindings.push_back({ joint.name, hardware_interface::HW_IF_POSITION, &joint.position_interface.state_ });
        }
        else if (state_if.name == hardware_interface::HW_IF_VELOCITY)
        {
          bindings.push_back({ joint.name, hardware_interface::HW_IF_VELOCITY, &joint.velocity_interface.state_ });
        }
        else if (state_if.name == hardware_interface::HW_IF_EFFORT ||
                 state_if.name == hardware_interface::HW_IF_TORQUE || state_if.name == hardware_interface::HW_IF_FORCE)
        {
          bindings.push_back({ joint.name, state_if.name, &joint.effort_interface.state_ });
        }
      }
    }
  }

  // Exported transmission actuators
  for (auto* actuator : exported_actuators_)
  {
    bindings.push_back(
        { actuator->joint_name, hardware_interface::HW_IF_POSITION, &actuator->position_interface.state_ });
    bindings.push_back(
        { actuator->joint_name, hardware_interface::HW_IF_VELOCITY, &actuator->velocity_interface.state_ });
    bindings.push_back({ actuator->joint_name, hardware_interface::HW_IF_EFFORT, &actuator->effort_interface.state_ });
  }

  // Add state interfaces for fts sensors
  for (auto& sensor : ft_sensor_data_)
  {
    for (const auto& ci : sensors_hw_info_[sensor.name])
    {
      if (ci.parameters.count(MUJOCO_TYPE_PARAM) > 0 && ci.parameters.at(MUJOCO_TYPE_PARAM) != MUJOCO_TYPE_FTS)
      {
        continue;
      }
      for (const auto& state_if : ci.state_interfaces)
      {
        if (state_if.name == "force.x")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.force.data.x() });
        }
        else if (state_if.name == "force.y")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.force.data.y() });
        }
        else if (state_if.name == "force.z")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.force.data.z() });
        }
        else if (state_if.name == "torque.x")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.torque.data.x() });
        }
        else if (state_if.name == "torque.y")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.torque.data.y() });
        }
        else if (state_if.name == "torque.z")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.torque.data.z() });
        }
      }
    }
  }

  // Add state interfaces for IMU sensors
  for (auto& sensor : imu_sensor_data_)
  {
    for (const auto& ci : sensors_hw_info_[sensor.name])
    {
      if (ci.parameters.count(MUJOCO_TYPE_PARAM) > 0 && ci.parameters.at(MUJOCO_TYPE_PARAM) != MUJOCO_TYPE_IMU)
      {
        continue;
      }
      for (const auto& state_if : ci.state_interfaces)
      {
        if (state_if.name == "orientation.x")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.orientation.data.x() });
        }
        else if (state_if.name == "orientation.y")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.orientation.data.y() });
        }
        else if (state_if.name == "orientation.z")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.orientation.data.z() });
        }
        else if (state_if.name == "orientation.w")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.orientation.data.w() });
        }
        else if (state_if.name == "angular_velocity.x")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.angular_velocity.data.x() });
        }
        else if (state_if.name == "angular_velocity.y")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.angular_velocity.data.y() });
        }
        else if (state_if.name == "angular_velocity.z")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.angular_velocity.data.z() });
        }
        else if (state_if.name == "linear_acceleration.x")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.linear_acceleration.data.x() });
        }
        else if (state_if.name == "linear_acceleration.y")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.linear_acceleration.data.y() });
        }
        else if (state_if.name == "linear_acceleration.z")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.linear_acceleration.data.z() });
        }
        // Add covariance interfaces, these aren't currently used but some controllers require them.
        // TODO: Is there MuJoCo covariance data we could use?
        else if (state_if.name.find("orientation_covariance") == 0)
        {
          // Convert the index from the end of the string, this doesn't really matter yet
          size_t idx = std::stoul(state_if.name.substr(23));
          if (idx < sensor.orientation_covariance.size())
          {
            bindings.push_back({ sensor.name, state_if.name, &sensor.orientation_covariance[idx] });
          }
        }
        else if (state_if.name.find("angular_velocity_covariance") == 0)
        {
          // Convert the index from the end of the string, this doesn't really matter yet
          size_t idx = std::stoul(state_if.name.substr(28));
          if (idx < sensor.angular_velocity_covariance.size())
          {
            bindings.push_back({ sensor.name, state_if.name, &sensor.angular_velocity_covariance[idx] });
          }
        }
        else if (state_if.name.find("linear_acceleration_covariance") == 0)
        {
          // Convert the index from the end of the string, this doesn't really matter yet
          size_t idx = std::stoul(state_if.name.substr(31));
          if (idx < sensor.linear_acceleration_covariance.size())
          {
            bindings.push_back({ sensor.name, state_if.name, &sensor.linear_acceleration_covariance[idx] });
          }
        }
      }
    }
  }

  // Add state interfaces for pose sensors
  for (auto& sensor : pose_sensor_data_)
  {
    for (const auto& ci : sensors_hw_info_[sensor.name])
    {
      if (ci.parameters.count(MUJOCO_TYPE_PARAM) > 0 && ci.parameters.at(MUJOCO_TYPE_PARAM) != MUJOCO_TYPE_POSE)
      {
        continue;
      }
      for (const auto& state_if : ci.state_interfaces)
      {
        if (state_if.name == "position.x")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.position.data.x() });
        }
        else if (state_if.name == "position.y")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.position.data.y() });
        }
        else if (state_if.name == "position.z")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.position.data.z() });
        }
        else if (state_if.name == "orientation.x")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.orientation.data.x() });
        }
        else if (state_if.name == "orientation.y")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.orientation.data.y() });
        }
        else if (state_if.name == "orientation.z")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.orientation.data.z() });
        }
        else if (state_if.name == "orientation.w")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.orientation.data.w() });
        }
      }
    }
  }

  // Add state interfaces for magnetometer sensors
  for (auto& sensor : magnetometer_sensor_data_)
  {
    for (const auto& ci : sensors_hw_info_[sensor.name])
    {
      if (ci.parameters.count(MUJOCO_TYPE_PARAM) > 0 && ci.parameters.at(MUJOCO_TYPE_PARAM) != MUJOCO_TYPE_MAGNETOMETER)
      {
        continue;
      }
      for (const auto& state_if : ci.state_interfaces)
      {
        if (state_if.name == "magnetic_field.x")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.magnetic_field.data.x() });
        }
        else if (state_if.name == "magnetic_field.y")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.magnetic_field.data.y() });
        }
        else if (state_if.name == "magnetic_field.z")
        {
          bindings.push_back({ sensor.name, state_if.name, &sensor.magnetic_field.data.z() });
        }
      }
    }
  }

  return bindings;
}

std::vector<MujocoSystemInterface::InterfaceBinding> MujocoSystemInterface::collect_command_interface_bindings()
{
  std::vector<InterfaceBinding> bindings;

  // Joint command interfaces
  for (auto& joint : urdf_joint_data_)
  {
    // Add command interfaces for joint hardware.
    if (auto it = joint_hw_info_.find(joint.name); it != joint_hw_info_.end())
    {
      for (const auto& command_if : it->second.command_interfaces)
      {
        if (command_if.name.find(hardware_interface::HW_IF_POSITION) != std::string::npos)
        {
          bindings.push_back({ joint.name, hardware_interface::HW_IF_POSITION, &joint.position_interface.command_ });
        }
        else if (command_if.name.find(hardware_interface::HW_IF_VELOCITY) != std::string::npos)
        {
          bindings.push_back({ joint.name, hardware_interface::HW_IF_VELOCITY, &joint.velocity_interface.command_ });
        }
        else if (command_if.name == hardware_interface::HW_IF_EFFORT ||
                 command_if.name == hardware_interface::HW_IF_TORQUE ||
                 command_if.name == hardware_interface::HW_IF_FORCE)
        {
          bindings.push_back({ joint.name, command_if.name, &joint.effort_interface.command_ });
        }
      }
    }
  }

  // Exported transmission actuators, last: write() hands their commands back from first_actuator_command_binding_ on.
  // Same rules as for a joint driving the actuator (see register_urdf_joints()); a plugin actuator gets none, as the
  // meaning of its single ctrl input is only known from the interface its joint declares.
  first_actuator_command_binding_ = bindings.size();
  for (auto* actuator : exported_actuators_)
  {
    const auto add = [&](const char* interface_name, InterfaceData& data) {
      bindings.push_back({ actuator->joint_name, interface_name, &data.command_ });
    };
    switch (actuator->actuator_type)
    {
      case ActuatorType::POSITION:
        add(hardware_interface::HW_IF_POSITION, actuator->position_interface);
        break;
      case ActuatorType::VELOCITY:
        if (actuator->has_pos_pid)
        {
          add(hardware_interface::HW_IF_POSITION, actuator->position_interface);
        }
        add(hardware_interface::HW_IF_VELOCITY, actuator->velocity_interface);
        break;
      case ActuatorType::MOTOR:
      case ActuatorType::CUSTOM:
        if (actuator->has_pos_pid)
        {
          add(hardware_interface::HW_IF_POSITION, actuator->position_interface);
        }
        if (actuator->has_vel_pid)
        {
          add(hardware_interface::HW_IF_VELOCITY, actuator->velocity_interface);
        }
        add(hardware_interface::HW_IF_EFFORT, actuator->effort_interface);
        break;
      default:
        break;
    }
  }

  return bindings;
}

#if ROS_DISTRO_HUMBLE
std::vector<hardware_interface::StateInterface> MujocoSystemInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> new_state_interfaces;
  for (const auto& binding : collect_state_interface_bindings())
  {
    new_state_interfaces.emplace_back(binding.prefix, binding.interface_name, binding.value);
  }
  return new_state_interfaces;
}

std::vector<hardware_interface::CommandInterface> MujocoSystemInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> new_command_interfaces;
  for (const auto& binding : collect_command_interface_bindings())
  {
    new_command_interfaces.emplace_back(binding.prefix, binding.interface_name, binding.value);
  }
  return new_command_interfaces;
}
#else
template <typename InterfaceT>
std::vector<MujocoSystemInterface::HandleBinding<InterfaceT>>
MujocoSystemInterface::build_bindings(const std::vector<InterfaceBinding>& bindings)
{
  std::vector<HandleBinding<InterfaceT>> handle_bindings;
  handle_bindings.reserve(bindings.size());
  for (const auto& binding : bindings)
  {
    auto handle = std::make_shared<InterfaceT>(binding.prefix, binding.interface_name);
    // Seed from the current value so a read/write before the next cycle sees the same value.
    std::ignore = handle->set_value(*binding.value, true);
    handle_bindings.push_back({ std::move(handle), binding.value });
  }
  return handle_bindings;
}

void MujocoSystemInterface::build_interface_handles()
{
  state_bindings_ = build_bindings<hardware_interface::StateInterface>(collect_state_interface_bindings());
  command_bindings_ = build_bindings<hardware_interface::CommandInterface>(collect_command_interface_bindings());
}

std::vector<hardware_interface::StateInterface::ConstSharedPtr> MujocoSystemInterface::on_export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> state_interfaces;
  state_interfaces.reserve(state_bindings_.size());
  for (const auto& binding : state_bindings_)
  {
    state_interfaces.push_back(binding.handle);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface::SharedPtr> MujocoSystemInterface::on_export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_interfaces;
  command_interfaces.reserve(command_bindings_.size());
  for (const auto& binding : command_bindings_)
  {
    command_interfaces.push_back(binding.handle);
  }
  return command_interfaces;
}

template <typename InterfaceT>
void MujocoSystemInterface::push_bindings_to_interfaces(const std::vector<HandleBinding<InterfaceT>>& bindings,
                                                        bool wait_for_lock)
{
  for (const auto& binding : bindings)
  {
    std::ignore = binding.handle->set_value(*binding.value, wait_for_lock);
  }
}

void MujocoSystemInterface::pull_commands_from_interfaces()
{
  for (const auto& binding : command_bindings_)
  {
    // Non-blocking: on a lock miss, leave the previous command in place.
    double command = *binding.value;
    if (binding.handle->get_value(command, false))
    {
      *binding.value = command;
    }
  }
}
#endif

hardware_interface::CallbackReturn MujocoSystemInterface::on_activate(const rclcpp_lifecycle::State& /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Activating MuJoCo hardware interface and starting Simulate threads...");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
MujocoSystemInterface::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating MuJoCo hardware interface and shutting down Simulate...");

  // TODO: Should we shut MuJoCo things down here or in the destructor?

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type
MujocoSystemInterface::prepare_command_mode_switch(const std::vector<std::string>& start_interfaces,
                                                   const std::vector<std::string>& stop_interfaces)
{
  if (!export_transmission_actuators_)
  {
    return hardware_interface::return_type::OK;
  }

  // Joints and actuators that will be commanded once the switch is done
  std::set<std::string> claimed_interfaces = claimed_command_interfaces_;
  for (const auto& interface : stop_interfaces)
  {
    claimed_interfaces.erase(interface);
  }
  claimed_interfaces.insert(start_interfaces.begin(), start_interfaces.end());
  std::set<std::string> claimed;
  for (const auto& interface : claimed_interfaces)
  {
    claimed.insert(interface.substr(0, interface.rfind('/')));
  }

  // An actuator of the transmission that can be commanded directly: not read_only there, and exported, i.e. not named
  // like a joint (a claim on that name is the joint's)
  const auto commandable = [this](const hardware_interface::ActuatorInfo& actuator) {
    return !is_read_only(actuator) && joint_hw_info_.count(actuator.name) == 0;
  };

  for (const auto& interface : start_interfaces)
  {
    const std::string resource = interface.substr(0, interface.rfind('/'));
    for (const auto& transmission : get_hardware_info().transmissions)
    {
      const bool is_joint =
          std::any_of(transmission.joints.begin(), transmission.joints.end(),
                      [&resource](const hardware_interface::JointInfo& joint) { return joint.name == resource; });
      const bool is_actuator = std::any_of(transmission.actuators.begin(), transmission.actuators.end(),
                                           [&](const hardware_interface::ActuatorInfo& actuator) {
                                             return actuator.name == resource && commandable(actuator);
                                           });

      if (is_joint)
      {
        for (const auto& actuator : transmission.actuators)
        {
          if (commandable(actuator) && claimed.count(actuator.name) > 0)
          {
            RCLCPP_ERROR(get_logger(),
                         "Cannot command '%s' while actuator '%s' is commanded directly: transmission '%s' would "
                         "override it.",
                         interface.c_str(), actuator.name.c_str(), transmission.name.c_str());
            return hardware_interface::return_type::ERROR;
          }
        }
        for (const auto& joint : transmission.joints)
        {
          if (claimed.count(joint.name) == 0)
          {
            RCLCPP_ERROR(get_logger(),
                         "Cannot command '%s' without joint '%s': transmission '%s' needs a command for every joint, "
                         "it maps a missing one to NaN.",
                         interface.c_str(), joint.name.c_str(), transmission.name.c_str());
            return hardware_interface::return_type::ERROR;
          }
        }
      }
      else if (is_actuator)
      {
        for (const auto& joint : transmission.joints)
        {
          if (claimed.count(joint.name) > 0)
          {
            RCLCPP_ERROR(get_logger(),
                         "Cannot command '%s' directly while joint '%s' is commanded through transmission '%s', "
                         "which would override it.",
                         interface.c_str(), joint.name.c_str(), transmission.name.c_str());
            return hardware_interface::return_type::ERROR;
          }
        }
      }
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type
MujocoSystemInterface::perform_command_mode_switch(const std::vector<std::string>& start_interfaces,
                                                   const std::vector<std::string>& stop_interfaces)
{
  auto update_joint_interface = [this](const std::string& interface_name, bool enabled) {
    const size_t delimiter_pos = interface_name.rfind('/');
    if (delimiter_pos == std::string::npos)
    {
      RCLCPP_ERROR(get_logger(), "Invalid interface name format: %s", interface_name.c_str());
      return;
    }

    std::string joint_name = interface_name.substr(0, delimiter_pos);
    std::string interface_type = interface_name.substr(delimiter_pos + 1);

    // Find the MuJoCoActuatorData in the vector
    auto joint_it = std::find_if(urdf_joint_data_.begin(), urdf_joint_data_.end(),
                                 [&joint_name](const URDFJointData& joint) { return joint.name == joint_name; });

    if (joint_it == urdf_joint_data_.end())
    {
      // An exported transmission actuator commanded directly
      auto exported_it = std::find_if(exported_actuators_.begin(), exported_actuators_.end(),
                                      [&joint_name](const MuJoCoActuatorData* actuator) {
                                        return actuator->joint_name == joint_name;
                                      });
      if (exported_it != exported_actuators_.end())
      {
        set_actuator_control_mode(**exported_it, enabled ? interface_type : "");
        RCLCPP_INFO(get_logger(), "Actuator %s: %s control %s", joint_name.c_str(), interface_type.c_str(),
                    enabled ? "enabled" : "disabled");
        return;
      }
      RCLCPP_WARN(get_logger(), "Joint %s not found in urdf_joint_data_", joint_name.c_str());
      return;
    }

    const auto actuator_names = get_joint_actuator_names(joint_name, get_hardware_info(), simulation_->model());

    // Collect every controllable MuJoCo actuator this joint drives. A transmission may map one joint to
    // several actuators (e.g. a hip/ankle differential), so the control mode must be applied to all of them.
    std::vector<MuJoCoActuatorData*> actuators;
    for (const auto& actuator_name : actuator_names)
    {
      auto actuator_it = std::find_if(mujoco_actuator_data_.begin(), mujoco_actuator_data_.end(),
                                      [&actuator_name](const MuJoCoActuatorData& actuator) {
                                        return actuator.joint_name == actuator_name;
                                      });
      if (actuator_it == mujoco_actuator_data_.end())
      {
        continue;
      }
      if (actuator_it->actuator_type == ActuatorType::PASSIVE)
      {
        RCLCPP_DEBUG(get_logger(), "Actuator %s is passive and cannot be controlled.", actuator_name.c_str());
        continue;
      }
      actuators.push_back(&(*actuator_it));
    }

    if (actuators.empty())
    {
      RCLCPP_WARN(get_logger(), "No controllable MuJoCo actuator found for joint %s", joint_name.c_str());
      return;
    }

    // Only one type of control mode can be active at a time. Reset the flags on every actuator
    // the joint drives before (re-)enabling the requested one.
    joint_it->is_position_control_enabled = false;
    joint_it->is_velocity_control_enabled = false;
    joint_it->is_effort_control_enabled = false;
    for (auto* actuator_it : actuators)
    {
      set_actuator_control_mode(*actuator_it, enabled ? interface_type : "");
    }

    if (!enabled)
    {
      RCLCPP_INFO(get_logger(), "Joint %s: %s control disabled", joint_name.c_str(), interface_type.c_str());
      return;
    }

    if (interface_type == hardware_interface::HW_IF_POSITION)
    {
      joint_it->is_position_control_enabled = true;
      RCLCPP_INFO(get_logger(), "Joint %s: position control enabled (velocity, effort disabled)", joint_name.c_str());
    }
    else if (interface_type == hardware_interface::HW_IF_VELOCITY)
    {
      joint_it->is_velocity_control_enabled = true;
      RCLCPP_INFO(get_logger(), "Joint %s: velocity control enabled (position, effort disabled)", joint_name.c_str());
    }
    else if (interface_type == hardware_interface::HW_IF_EFFORT || interface_type == hardware_interface::HW_IF_TORQUE ||
             interface_type == hardware_interface::HW_IF_FORCE)
    {
      joint_it->is_effort_control_enabled = true;
      RCLCPP_INFO(get_logger(), "Joint %s: %s control enabled (position, velocity disabled)", joint_name.c_str(),
                  interface_type.c_str());
    }
  };

  // Disable stopped interfaces
  for (const auto& interface : stop_interfaces)
  {
    update_joint_interface(interface, false);
  }

  // Enable started interfaces
  for (const auto& interface : start_interfaces)
  {
    update_joint_interface(interface, true);
  }

  // Only prepare_command_mode_switch() reads it, with export_transmission_actuators
  if (export_transmission_actuators_)
  {
    for (const auto& interface : stop_interfaces)
    {
      claimed_command_interfaces_.erase(interface);
    }
    claimed_command_interfaces_.insert(start_interfaces.begin(), start_interfaces.end());
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MujocoSystemInterface::read(const rclcpp::Time& time, const rclcpp::Duration& /*period*/)
{
  // Snapshot the per-step control state to avoid having to copy the whole scene data.
  simulation_->copy_control_state(control_state_);

  // Let plugins rewrite the state, in order, before anything below reads it.
  if (mj_data_read_)
  {
    const auto to_data = [](mjtNum* dst, const std::vector<mjtNum>& src) {
      mju_copy(dst, src.data(), static_cast<int>(src.size()));
    };
    const auto from_data = [](std::vector<mjtNum>& dst, const mjtNum* src) {
      std::copy(src, src + dst.size(), dst.begin());
    };
    mj_data_read_->time = control_state_.time;
    to_data(mj_data_read_->qpos, control_state_.qpos);
    to_data(mj_data_read_->qvel, control_state_.qvel);
    to_data(mj_data_read_->act, control_state_.act);
    to_data(mj_data_read_->qfrc_actuator, control_state_.qfrc_actuator);
    to_data(mj_data_read_->sensordata, control_state_.sensordata);
    to_data(mj_data_read_->ctrl, control_state_.ctrl);
    for (auto& plugin : plugin_instances_)
    {
      plugin->update_read(simulation_->model(), mj_data_read_);
    }
    from_data(control_state_.qpos, mj_data_read_->qpos);
    from_data(control_state_.qvel, mj_data_read_->qvel);
    from_data(control_state_.act, mj_data_read_->act);
    from_data(control_state_.qfrc_actuator, mj_data_read_->qfrc_actuator);
    from_data(control_state_.sensordata, mj_data_read_->sensordata);
    from_data(control_state_.ctrl, mj_data_read_->ctrl);
  }

  // Joint states
  actuator_state_msg_.header.stamp = time;
  actuator_state_msg_.position.clear();
  actuator_state_msg_.velocity.clear();
  actuator_state_msg_.effort.clear();
  for (auto& actuator_state : mujoco_actuator_data_)
  {
    actuator_state.position_interface.state_ = control_state_.qpos[actuator_state.mj_pos_adr];
    actuator_state.velocity_interface.state_ = control_state_.qvel[actuator_state.mj_vel_adr];
    actuator_state.effort_interface.state_ = control_state_.qfrc_actuator[actuator_state.mj_vel_adr];
    actuator_state_msg_.position.push_back(actuator_state.position_interface.state_);
    actuator_state_msg_.velocity.push_back(actuator_state.velocity_interface.state_);
    actuator_state_msg_.effort.push_back(actuator_state.effort_interface.state_);
  }
  // Publish actuator states
  if (actuator_state_realtime_publisher_)
  {
#if ROS_DISTRO_HUMBLE
    actuator_state_realtime_publisher_->tryPublish(actuator_state_msg_);
#else
    actuator_state_realtime_publisher_->try_publish(actuator_state_msg_);
#endif
  }

  actuator_state_to_joint_state();

  // IMU Sensor data
  for (auto& data : imu_sensor_data_)
  {
    if (!data.update_rate.is_update_due(control_state_.time))
    {
      continue;
    }
    data.orientation.data.w() = control_state_.sensordata[data.orientation.mj_sensor_index];
    data.orientation.data.x() = control_state_.sensordata[data.orientation.mj_sensor_index + 1];
    data.orientation.data.y() = control_state_.sensordata[data.orientation.mj_sensor_index + 2];
    data.orientation.data.z() = control_state_.sensordata[data.orientation.mj_sensor_index + 3];

    data.angular_velocity.data.x() = control_state_.sensordata[data.angular_velocity.mj_sensor_index];
    data.angular_velocity.data.y() = control_state_.sensordata[data.angular_velocity.mj_sensor_index + 1];
    data.angular_velocity.data.z() = control_state_.sensordata[data.angular_velocity.mj_sensor_index + 2];

    data.linear_acceleration.data.x() = control_state_.sensordata[data.linear_acceleration.mj_sensor_index];
    data.linear_acceleration.data.y() = control_state_.sensordata[data.linear_acceleration.mj_sensor_index + 1];
    data.linear_acceleration.data.z() = control_state_.sensordata[data.linear_acceleration.mj_sensor_index + 2];

    add_sensor_noise(data.orientation.data, data.orientation_noise_stddev, data.noise);
    add_sensor_noise(data.angular_velocity.data, data.angular_velocity_noise_stddev, data.noise);
    add_sensor_noise(data.linear_acceleration.data, data.linear_acceleration_noise_stddev, data.noise);
  }

  // FT Sensor data
  for (auto& data : ft_sensor_data_)
  {
    if (!data.update_rate.is_update_due(control_state_.time))
    {
      continue;
    }
    data.force.data.x() = -control_state_.sensordata[data.force.mj_sensor_index];
    data.force.data.y() = -control_state_.sensordata[data.force.mj_sensor_index + 1];
    data.force.data.z() = -control_state_.sensordata[data.force.mj_sensor_index + 2];

    data.torque.data.x() = -control_state_.sensordata[data.torque.mj_sensor_index];
    data.torque.data.y() = -control_state_.sensordata[data.torque.mj_sensor_index + 1];
    data.torque.data.z() = -control_state_.sensordata[data.torque.mj_sensor_index + 2];

    add_sensor_noise(data.force.data, data.force_noise_stddev, data.noise);
    add_sensor_noise(data.torque.data, data.torque_noise_stddev, data.noise);
  }

  // pose sensor data
  for (auto& data : pose_sensor_data_)
  {
    if (!data.update_rate.is_update_due(control_state_.time))
    {
      continue;
    }
    data.position.data.x() = control_state_.sensordata[data.position.mj_sensor_index];
    data.position.data.y() = control_state_.sensordata[data.position.mj_sensor_index + 1];
    data.position.data.z() = control_state_.sensordata[data.position.mj_sensor_index + 2];

    data.orientation.data.w() = control_state_.sensordata[data.orientation.mj_sensor_index];
    data.orientation.data.x() = control_state_.sensordata[data.orientation.mj_sensor_index + 1];
    data.orientation.data.y() = control_state_.sensordata[data.orientation.mj_sensor_index + 2];
    data.orientation.data.z() = control_state_.sensordata[data.orientation.mj_sensor_index + 3];

    add_sensor_noise(data.position.data, data.position_noise_stddev, data.noise);
    add_sensor_noise(data.orientation.data, data.orientation_noise_stddev, data.noise);
  }

  // Magnetometer sensor data
  for (auto& data : magnetometer_sensor_data_)
  {
    if (!data.update_rate.is_update_due(control_state_.time))
    {
      continue;
    }
    data.magnetic_field.data.x() = control_state_.sensordata[data.magnetic_field.mj_sensor_index];
    data.magnetic_field.data.y() = control_state_.sensordata[data.magnetic_field.mj_sensor_index + 1];
    data.magnetic_field.data.z() = control_state_.sensordata[data.magnetic_field.mj_sensor_index + 2];

    add_sensor_noise(data.magnetic_field.data, data.magnetic_field_noise_stddev, data.noise);
  }

  // Publish Odometry
  if (free_joint_id_ != -1 && floating_base_realtime_publisher_)
  {
    floating_base_msg_.header.stamp = time;

    // Position
    floating_base_msg_.pose.pose.position.x = control_state_.qpos[free_joint_qpos_adr_];
    floating_base_msg_.pose.pose.position.y = control_state_.qpos[free_joint_qpos_adr_ + 1];
    floating_base_msg_.pose.pose.position.z = control_state_.qpos[free_joint_qpos_adr_ + 2];

    // Orientation (MuJoCo is w, x, y, z)
    floating_base_msg_.pose.pose.orientation.w = control_state_.qpos[free_joint_qpos_adr_ + 3];
    floating_base_msg_.pose.pose.orientation.x = control_state_.qpos[free_joint_qpos_adr_ + 4];
    floating_base_msg_.pose.pose.orientation.y = control_state_.qpos[free_joint_qpos_adr_ + 5];
    floating_base_msg_.pose.pose.orientation.z = control_state_.qpos[free_joint_qpos_adr_ + 6];

    // Linear Velocity
    floating_base_msg_.twist.twist.linear.x = control_state_.qvel[free_joint_qvel_adr_];
    floating_base_msg_.twist.twist.linear.y = control_state_.qvel[free_joint_qvel_adr_ + 1];
    floating_base_msg_.twist.twist.linear.z = control_state_.qvel[free_joint_qvel_adr_ + 2];

    // Angular Velocity
    floating_base_msg_.twist.twist.angular.x = control_state_.qvel[free_joint_qvel_adr_ + 3];
    floating_base_msg_.twist.twist.angular.y = control_state_.qvel[free_joint_qvel_adr_ + 4];
    floating_base_msg_.twist.twist.angular.z = control_state_.qvel[free_joint_qvel_adr_ + 5];

#if ROS_DISTRO_HUMBLE
    floating_base_realtime_publisher_->tryPublish(floating_base_msg_);
#else
    floating_base_realtime_publisher_->try_publish(floating_base_msg_);
#endif
  }

#if !ROS_DISTRO_HUMBLE
  // Refresh the exported StateInterface handles now that state has been updated.
  push_bindings_to_interfaces(state_bindings_, /*wait_for_lock=*/false);
#endif

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MujocoSystemInterface::write(const rclcpp::Time& /*time*/,
                                                             const rclcpp::Duration& period)
{
#if !ROS_DISTRO_HUMBLE
  // Refresh command_ doubles from the exported CommandInterface handles before using them below.
  pull_commands_from_interfaces();
#endif

  // Update mimic joints
  for (auto& joint : urdf_joint_data_)
  {
    if (joint.is_mimic)
    {
      joint.position_interface.command_ =
          joint.mimic_multiplier * urdf_joint_data_.at(joint.mimicked_joint_index).position_interface.command_;
      joint.velocity_interface.command_ =
          joint.mimic_multiplier * urdf_joint_data_.at(joint.mimicked_joint_index).velocity_interface.command_;
      joint.effort_interface.command_ =
          joint.mimic_multiplier * urdf_joint_data_.at(joint.mimicked_joint_index).effort_interface.command_;
    }
  }

  joint_command_to_actuator_command(export_transmission_actuators_);
#if !ROS_DISTRO_HUMBLE
  // Unlike the joint commands, the exported actuator commands are also written by the transmissions. Hand them back
  // to the command interfaces, so a controller taking an actuator over from its joints starts from the command the
  // actuator currently gets, not from a stale one.
  for (std::size_t i = first_actuator_command_binding_; i < command_bindings_.size(); ++i)
  {
    std::ignore = command_bindings_[i].handle->set_value(*command_bindings_[i].value, false);
  }
#endif

  // portable lambda function to compute pid command using either function name for the correct distro
  auto pid_compute_command = [](auto& pid, const auto& error, const auto& period_t) -> double {
#if ROS_DISTRO_HUMBLE
    return pid->computeCommand(error, period_t);
#else
    return pid->compute_command(error, period_t);
#endif
  };

  mjData* control_data = plugin_instances_.empty() ? mj_data_control_ : simulation_->acquire_data_snapshot();

  // Mirror the sim's actual ctrl so entries we do not command below (e.g., passive actuators)
  // are staged with their current values rather than a possibly stale snapshot.
  mju_copy(control_data->ctrl, control_state_.ctrl.data(), static_cast<int>(control_state_.ctrl.size()));

  // Update control data based on the latest readings
  for (auto& actuator : mujoco_actuator_data_)
  {
    if (actuator.actuator_type == ActuatorType::PASSIVE)
    {
      continue;
    }
    if (actuator.is_position_control_enabled)
    {
      control_data->ctrl[actuator.mj_actuator_id] = actuator.position_interface.command_;
    }
    else if (actuator.is_position_pid_control_enabled)
    {
      const double error = actuator.position_interface.command_ - control_state_.qpos[actuator.mj_pos_adr];
      control_data->ctrl[actuator.mj_actuator_id] = pid_compute_command(actuator.pos_pid, error, period);
    }
    else if (actuator.is_velocity_control_enabled)
    {
      control_data->ctrl[actuator.mj_actuator_id] = actuator.velocity_interface.command_;
    }
    else if (actuator.is_velocity_pid_control_enabled)
    {
      const double error = actuator.velocity_interface.command_ - control_state_.qvel[actuator.mj_vel_adr];
      control_data->ctrl[actuator.mj_actuator_id] = pid_compute_command(actuator.vel_pid, error, period);
    }
    else if (actuator.is_effort_control_enabled)
    {
      control_data->ctrl[actuator.mj_actuator_id] = actuator.effort_interface.command_;
    }
  }

  // Update plugins, in order. This enables plugins to read and rewrite ctrl/qfrc_applied
  // immediately before they are sent to the simulation.
  for (auto& plugin : plugin_instances_)
  {
    plugin->update_write(simulation_->model(), control_data);
  }

  // Trigger to simulation to update its control inputs (this locks)
  simulation_->apply_control_data(control_data);

  return hardware_interface::return_type::OK;
}

template <typename Fn>
void for_each_matched_joint_actuator(std::vector<URDFJointData>& joints, std::vector<MuJoCoActuatorData>& actuators,
                                     Fn&& fn)
{
  for (auto& joint : joints)
  {
    std::for_each(actuators.begin(), actuators.end(), [&](auto& actuator_interface) {
      if (actuator_interface.joint_name == joint.name)
      {
        fn(joint, actuator_interface);
      }
    });
  }
}

void MujocoSystemInterface::actuator_state_to_joint_state()
{
  // Seed the passthrough from the direct name match. This is the only source for a joint with no
  // transmission; for a joint that has one, the transmission overwrites it below.
  for_each_matched_joint_actuator(urdf_joint_data_, mujoco_actuator_data_, [](auto& joint, auto& actuator_interface) {
    joint.position_interface.transmission_passthrough_ = actuator_interface.position_interface.state_;
    joint.velocity_interface.transmission_passthrough_ = actuator_interface.velocity_interface.state_;
    joint.effort_interface.transmission_passthrough_ = actuator_interface.effort_interface.state_;
  });

  // Use transmission to get joint state from actuator
  // actuator: MuJoCo -> transmission
  std::for_each(mujoco_actuator_data_.begin(), mujoco_actuator_data_.end(),
                [](auto& actuator_interface) { actuator_interface.copy_state_to_transmission(); });

  // transmission: actuator -> joint
  std::for_each(transmission_instances_.begin(), transmission_instances_.end(),
                [](auto& transmission) { transmission->actuator_to_joint(); });

  // joint: transmission -> state
  std::for_each(urdf_joint_data_.begin(), urdf_joint_data_.end(),
                [](auto& joint_interface) { joint_interface.copy_state_from_transmission(); });
}

void MujocoSystemInterface::joint_command_to_actuator_command(bool claimed_commands_only)
{
  if (claimed_commands_only)
  {
    // The passthrough still holds the state from read(). Whatever the transmissions don't write below stays NaN, and
    // that actuator keeps its own command.
    std::for_each(mujoco_actuator_data_.begin(), mujoco_actuator_data_.end(),
                  [](auto& actuator_interface) { actuator_interface.clear_transmission(); });
  }

  // Seed the passthrough from the direct name match, same as actuator_state_to_joint_state(), so both
  // directions apply it before the transmission step below overwrites it.
  for_each_matched_joint_actuator(urdf_joint_data_, mujoco_actuator_data_, [](auto& joint, auto& actuator_interface) {
    if (actuator_interface.actuator_type == ActuatorType::PASSIVE)
    {
      return;
    }
    actuator_interface.position_interface.transmission_passthrough_ = joint.position_interface.command_;
    actuator_interface.velocity_interface.transmission_passthrough_ = joint.velocity_interface.command_;
    actuator_interface.effort_interface.transmission_passthrough_ = joint.effort_interface.command_;
  });

  // Use transmission to transform joint command to actuator space
  std::for_each(urdf_joint_data_.begin(), urdf_joint_data_.end(), [claimed_commands_only](auto& joint_interface) {
    claimed_commands_only ? joint_interface.copy_claimed_command_to_transmission() :
                            joint_interface.copy_command_to_transmission();
  });

  // transmission -> actuator
  std::for_each(transmission_instances_.begin(), transmission_instances_.end(),
                [](auto& transmission) { transmission->joint_to_actuator(); });

  // set the commands to the MuJoCo actuators
  std::for_each(mujoco_actuator_data_.begin(), mujoco_actuator_data_.end(),
                [claimed_commands_only](auto& actuator_interface) {
                  claimed_commands_only ? actuator_interface.copy_finite_command_from_transmission() :
                                          actuator_interface.copy_command_from_transmission();
                });
}

bool MujocoSystemInterface::register_mujoco_actuators()
{
  mujoco_actuator_data_.clear();
  mujoco_actuator_data_.resize(simulation_->model()->nu);

  // Pull the name of the file to load for starting config, if present. We only override start position if that
  // parameter exists and it is not an empty string
  override_mujoco_actuator_positions_ = false;
  const auto override_start_position_file_maybe = get_hardware_parameter("override_start_position_file");
  if (override_start_position_file_maybe.has_value())
  {
    override_mujoco_actuator_positions_ = !override_start_position_file_maybe->empty();
  }

  // If we have that file present, load the initial positions from that file to the appropriate simulation_->data() structures
  if (override_mujoco_actuator_positions_)
  {
    const std::string& override_start_position_file = *override_start_position_file_maybe;
    bool success = set_override_start_positions(override_start_position_file);
    if (!success)
    {
      RCLCPP_ERROR(get_logger(),
                   "Failed to load override start positions from %s. Falling back to urdf initial positions.",
                   override_start_position_file.c_str());
      override_mujoco_actuator_positions_ = false;
    }
    else
    {
      RCLCPP_INFO(get_logger(), "Loaded initial positions from file %s.", override_start_position_file.c_str());
    }
  }
  else
  {
    RCLCPP_INFO(get_logger(),
                "override_start_position_file not passed. Loading initial positions from ros2_control xacro.");
  }

  for (int i = 0; i < simulation_->model()->nu; i++)
  {
    RCLCPP_DEBUG(get_logger(), "Registering MuJoCo actuator %ld/%ld", static_cast<long>(i + 1),
                 static_cast<long>(simulation_->model()->nu));
    MuJoCoActuatorData& actuator_data = mujoco_actuator_data_.at(i);

    // Get the name of the joint/tendon corresponding to the actuator ID
    // Get the transmission type and target ID
    int trn_type = simulation_->model()->actuator_trntype[i];
    int target_id = simulation_->model()->actuator_trnid[i * 2];  // The first index of the pair

    // Get the name of the actuator
    const char* act_name = mj_id2name(simulation_->model(), mjOBJ_ACTUATOR, i);
    if (!act_name)
    {
      act_name = "unnamed";
    }

    if (trn_type == mjTRN_JOINT)
    {
      // <motor name="joint1_motor" joint="actuator1" gear="1"/>
      // this should get actuator1 as actuator_name
      const char* joint_name = mj_id2name(simulation_->model(), mjOBJ_JOINT, target_id);
      if (joint_name)
      {
        actuator_data.joint_name = std::string(joint_name);
        RCLCPP_INFO(get_logger(), "Registering MuJoCo actuator '%s' for joint '%s'", actuator_data.joint_name.c_str(),
                    joint_name);
      }
      else
      {
        RCLCPP_ERROR(get_logger(), "Failed to find joint name for actuator '%s'", act_name);
        return false;
      }
    }
    else if (trn_type == mjTRN_TENDON)
    {
      // For tendon actuators, look up a joint with the same name as the actuator!
      // This is hacky but essentially what happened before the transmissions change, which was also hacky.
      int joint_id = mj_name2id(simulation_->model(), mjOBJ_JOINT, act_name);
      if (joint_id != -1)
      {
        target_id = joint_id;
        actuator_data.joint_name = std::string(act_name);
        RCLCPP_INFO(get_logger(), "Registering MuJoCo tendon actuator '%s' using joint state", act_name);
      }
      else
      {
        RCLCPP_ERROR(get_logger(),
                     "Tendon actuator '%s' has no matching joint. Tendon actuators must be named the same as a joint "
                     "that they will control.",
                     act_name);
        return false;
      }
    }
    else if (trn_type == mjTRN_SITE)
    {
      actuator_data.joint_name = std::string(act_name);
    }
    else
    {
      RCLCPP_ERROR(get_logger(), "Unsupported transmission type '%d' for actuator '%s'", trn_type, act_name);
      return false;
    }
    actuator_data.mj_actuator_id = i;
    actuator_data.mj_pos_adr = simulation_->model()->jnt_qposadr[target_id];
    actuator_data.mj_vel_adr = simulation_->model()->jnt_dofadr[target_id];
    actuator_data.mj_joint_type = simulation_->model()->jnt_type[target_id];
    actuator_data.actuator_type = getActuatorType(simulation_->model(), actuator_data.mj_actuator_id);

    // Initialize PID controllers for actuators that have them configured
    const auto initialize_position_pids = [&]() -> bool {
// after humble has an additional argument in the PidROS constructor, and uses a different function to initialize from parameters
#if ROS_DISTRO_HUMBLE
      actuator_data.pos_pid = std::make_shared<control_toolbox::PidROS>(
          get_node(), "pid_gains.position." + actuator_data.joint_name, false);
      actuator_data.pos_pid->initPid();
      const auto gains = actuator_data.pos_pid->getGains();
#else
      actuator_data.pos_pid = std::make_shared<control_toolbox::PidROS>(
          get_node(), "pid_gains.position." + actuator_data.joint_name, "", false);
      actuator_data.pos_pid->initialize_from_ros_parameters();
      const auto gains = actuator_data.pos_pid->get_gains();
#endif
      return std::isfinite(gains.p_gain_) && std::isfinite(gains.i_gain_) && std::isfinite(gains.d_gain_);
    };

    const auto initialize_velocity_pids = [&]() -> bool {
// after humble has an additional argument in the PidROS constructor, and uses a different function to initialize from parameters
#if ROS_DISTRO_HUMBLE
      actuator_data.vel_pid = std::make_shared<control_toolbox::PidROS>(
          get_node(), "pid_gains.velocity." + actuator_data.joint_name, false);
      actuator_data.vel_pid->initPid();
      const auto gains = actuator_data.vel_pid->getGains();
#else
      actuator_data.vel_pid = std::make_shared<control_toolbox::PidROS>(
          get_node(), "pid_gains.velocity." + actuator_data.joint_name, "", false);
      actuator_data.vel_pid->initialize_from_ros_parameters();
      const auto gains = actuator_data.vel_pid->get_gains();
#endif
      return std::isfinite(gains.p_gain_) && std::isfinite(gains.i_gain_) && std::isfinite(gains.d_gain_);
    };

    if (actuator_data.actuator_type == ActuatorType::VELOCITY)
    {
      actuator_data.has_pos_pid = initialize_position_pids();
    }
    else if (actuator_data.actuator_type == ActuatorType::MOTOR || actuator_data.actuator_type == ActuatorType::CUSTOM)
    {
      actuator_data.has_pos_pid = initialize_position_pids();
      actuator_data.has_vel_pid = initialize_velocity_pids();
    }
    RCLCPP_DEBUG(get_logger(), "Successfully registered actuator '%s'", act_name);
  }

  // now look out for the MuJoCo joints that do not have any actuator associated with them
  for (int jnt_id = 0; jnt_id < simulation_->model()->njnt; jnt_id++)
  {
    const auto actuator_it =
        std::find_if(mujoco_actuator_data_.cbegin(), mujoco_actuator_data_.cend(),
                     [mj_model = simulation_->model(), jnt_id](const MuJoCoActuatorData& actuator) {
                       return actuator.mj_pos_adr == mj_model->jnt_qposadr[jnt_id];
                     });
    if (actuator_it == mujoco_actuator_data_.cend() && simulation_->model()->jnt_type[jnt_id] != mjJNT_FREE &&
        simulation_->model()->jnt_type[jnt_id] != mjJNT_BALL)
    {
      // no actuator found for this joint, register a passive actuator
      MuJoCoActuatorData passive_actuator;
      passive_actuator.joint_name = std::string(mj_id2name(simulation_->model(), mjOBJ_JOINT, jnt_id));
      const bool is_mimic = is_mimic_joint(passive_actuator.joint_name, get_hardware_info());
      RCLCPP_INFO_EXPRESSION(get_logger(), !is_mimic,
                             "MuJoCo joint '%s' has no associated actuator. Registering as a passive joint.",
                             passive_actuator.joint_name.c_str());
      RCLCPP_INFO_EXPRESSION(get_logger(), is_mimic,
                             "MuJoCo joint '%s' is a mimic joint and has no associated actuator.",
                             passive_actuator.joint_name.c_str());
      passive_actuator.mj_pos_adr = simulation_->model()->jnt_qposadr[jnt_id];
      passive_actuator.mj_vel_adr = simulation_->model()->jnt_dofadr[jnt_id];
      passive_actuator.mj_joint_type = simulation_->model()->jnt_type[jnt_id];
      passive_actuator.actuator_type = ActuatorType::PASSIVE;
      mujoco_actuator_data_.push_back(passive_actuator);
    }
  }

  // Override initial positions with a keyframe if specified
  if (!override_mujoco_actuator_positions_)
  {
    const std::string keyframe_name = get_hardware_parameter_or("initial_keyframe", "");
    if (!keyframe_name.empty())
    {
      initial_keyframe_ = keyframe_name;
      RCLCPP_INFO(get_logger(), "Applying initial keyframe: '%s'", initial_keyframe_.c_str());
      override_mujoco_actuator_positions_ = simulation_->apply_keyframe(initial_keyframe_);
      if (!override_mujoco_actuator_positions_)
      {
        RCLCPP_ERROR(get_logger(), "Failed to apply initial keyframe: '%s'", initial_keyframe_.c_str());
        return false;
      }
    }
  }

  // Set initial values if they are set in the info, or from override start position file
  if (override_mujoco_actuator_positions_)
  {
    RCLCPP_DEBUG(get_logger(),
                 "Initializing actuator position states from override start position file for %zu actuators.",
                 mujoco_actuator_data_.size());

    for (auto& actuator_data : mujoco_actuator_data_)
    {
      actuator_data.position_interface.state_ = simulation_->data()->qpos[actuator_data.mj_pos_adr];
      actuator_data.velocity_interface.state_ = simulation_->data()->qvel[actuator_data.mj_vel_adr];
      // We never set data for effort from an initial conditions file
      actuator_data.effort_interface.state_ = 0.0;

      if (actuator_data.actuator_type != ActuatorType::PASSIVE)
      {
        actuator_data.position_interface.command_ = actuator_data.position_interface.state_;
        actuator_data.velocity_interface.command_ = actuator_data.velocity_interface.state_;
        actuator_data.effort_interface.command_ = actuator_data.effort_interface.state_;
      }
    }
  }
  return true;
}

void MujocoSystemInterface::register_urdf_joints(const hardware_interface::HardwareInfo& hardware_info)
{
  // portable lambda function to get pid gains using either function name for the correct distro
#if !ROS_DISTRO_HUMBLE
  auto get_pid_gains = [](auto& pid) -> control_toolbox::Pid::Gains { return pid->get_gains(); };
#endif

  RCLCPP_INFO(get_logger(), "Registering joints...");
  urdf_joint_data_.resize(hardware_info.joints.size());

  for (size_t joint_index = 0; joint_index < hardware_info.joints.size(); joint_index++)
  {
    auto joint = hardware_info.joints.at(joint_index);
    const auto actuator_names = get_joint_actuator_names(joint.name, hardware_info, simulation_->model());

    // Get the information for the URDF Joint data
    URDFJointData& joint_data = urdf_joint_data_.at(joint_index);
    joint_data.name = joint.name;

    // check if mimicked
    if (joint.parameters.find("mimic") != joint.parameters.end())
    {
      const auto mimicked_joint = joint.parameters.at("mimic");
      const auto mimicked_joint_it = std::find_if(hardware_info.joints.begin(), hardware_info.joints.end(),
                                                  [&mimicked_joint](const hardware_interface::ComponentInfo& info) {
                                                    return info.name == mimicked_joint;
                                                  });
      if (mimicked_joint_it == hardware_info.joints.end())
      {
        throw std::runtime_error(std::string("Mimicked joint '") + mimicked_joint + "' not found");
      }
      joint_data.is_mimic = true;
      joint_data.mimicked_joint_index = std::distance(hardware_info.joints.begin(), mimicked_joint_it);

      auto param_it = joint.parameters.find("multiplier");
      if (param_it != joint.parameters.end())
      {
        joint_data.mimic_multiplier = std::stod(joint.parameters.at("multiplier"));
      }
      else
      {
        joint_data.mimic_multiplier = 1.0;
      }
      RCLCPP_INFO_EXPRESSION(get_logger(), joint_data.is_mimic,
                             "Joint : '%s' is a mimic joint mimicking joint '%s' with multiplier '%.2f'",
                             joint.name.c_str(), hardware_info.joints.at(joint_data.mimicked_joint_index).name.c_str(),
                             joint_data.mimic_multiplier);
      if (!joint.command_interfaces.empty())
      {
        RCLCPP_ERROR(
            get_logger(),
            "Joint : '%s' is a mimic joint but has command interfaces defined. Command interfaces for mimic joints "
            "will be ignored and this joint will be only mimicked.",
            joint.name.c_str());
        joint.command_interfaces.clear();
      }
    }

    // Resolve every non-passive MuJoCo actuator that this ros2_control joint drives.
    std::vector<MuJoCoActuatorData*> joint_actuators;
    for (const auto& actuator_name : actuator_names)
    {
      auto actuator_it = std::find_if(
          mujoco_actuator_data_.begin(), mujoco_actuator_data_.end(),
          [&actuator_name, this](const MuJoCoActuatorData& actuator) {
            return (actuator.actuator_type != ActuatorType::PASSIVE) &&
                   ((mj_id2name(simulation_->model(), mjOBJ_ACTUATOR, actuator.mj_actuator_id) == actuator_name) ||
                    (actuator.joint_name == actuator_name));
          });
      if (actuator_it != mujoco_actuator_data_.end())
      {
        RCLCPP_INFO(get_logger(), "Found the actuator '%s' for joint '%s'", actuator_name.c_str(), joint.name.c_str());
        joint_actuators.push_back(&(*actuator_it));
      }
      else
      {
        RCLCPP_WARN(get_logger(), "Unable to find the actuator '%s' for joint '%s'", actuator_name.c_str(),
                    joint.name.c_str());
      }
    }
    // A plugin actuator has one ctrl input and no way to be told which command mode is active, so more than one
    // command interface would be ambiguous. Fail loudly instead of letting the last-registered mode win silently.
    if (joint.command_interfaces.size() > 1 &&
        std::any_of(joint_actuators.begin(), joint_actuators.end(),
                    [](const MuJoCoActuatorData* actuator) { return actuator->actuator_type == ActuatorType::PLUGIN; }))
    {
      throw std::runtime_error("Joint '" + joint.name +
                               "' is driven by a MuJoCo plugin actuator, which supports exactly one command interface, "
                               "but " +
                               std::to_string(joint.command_interfaces.size()) + " were declared.");
    }

    const bool actuator_exists = !joint_actuators.empty();
    // This isn't a failure the joint just won't be controllable
    RCLCPP_INFO_EXPRESSION(get_logger(), !actuator_exists && !joint_data.is_mimic,
                           "Failed to find actuator for joint : %s. This joint will be treated as a passive joint.",
                           joint.name.c_str());
    RCLCPP_INFO_EXPRESSION(get_logger(), joint.command_interfaces.empty() && !joint_data.is_mimic,
                           "Joint : %s is a passive joint", joint.name.c_str());
    if (!joint.command_interfaces.empty() && !actuator_exists)
    {
      RCLCPP_ERROR(get_logger(),
                   "Joint : %s has command interfaces defined but no matching actuator in the MuJoCo model. This joint "
                   "will be treated as a passive joint and no command interfaces will be exported.",
                   joint.name.c_str());
      joint.command_interfaces.clear();
    }

    // Add to the joint hw information map
    joint_hw_info_.insert(std::make_pair(joint.name, joint));

    auto get_initial_value = [this](const hardware_interface::InterfaceInfo& interface_info) {
      if (!interface_info.initial_value.empty())
      {
        double value = std::stod(interface_info.initial_value);
        return value;
      }
      else
      {
        return 0.0;
      }
    };

    // Set initial values to joint interfaces if they are set in the info
    if (!override_mujoco_actuator_positions_)
    {
      override_urdf_joint_positions_ = true;
      for (const auto& state_if : joint.state_interfaces)
      {
        if (state_if.name == hardware_interface::HW_IF_POSITION)
        {
          joint_data.position_interface.state_ = get_initial_value(state_if);
        }
        else if (state_if.name == hardware_interface::HW_IF_VELOCITY)
        {
          joint_data.velocity_interface.state_ = get_initial_value(state_if);
        }
        else if (state_if.name == hardware_interface::HW_IF_EFFORT ||
                 state_if.name == hardware_interface::HW_IF_TORQUE || state_if.name == hardware_interface::HW_IF_FORCE)
        {
          // We never set data for effort from an initial conditions file, so just default to the initial value if it exists.
          joint_data.effort_interface.state_ = get_initial_value(state_if);
        }

        // Copy the initial state also to the command interfaces
        joint_data.position_interface.command_ = joint_data.position_interface.state_;
        joint_data.velocity_interface.command_ = joint_data.velocity_interface.state_;
        joint_data.effort_interface.command_ = joint_data.effort_interface.state_;
      }
    }

    // Command interfaces
    // sort the interfaces so that the order is as follows Position, Velocity, Effort, Anything else
    std::vector<std::string> joint_cmd_itfs = {};
    std::transform(joint.command_interfaces.begin(), joint.command_interfaces.end(), std::back_inserter(joint_cmd_itfs),
                   [](const hardware_interface::InterfaceInfo& interface_info) { return interface_info.name; });
    const auto command_interface_names =
        get_interfaces_in_order(joint_cmd_itfs, { hardware_interface::HW_IF_POSITION,
                                                  hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_EFFORT,
                                                  hardware_interface::HW_IF_TORQUE, hardware_interface::HW_IF_FORCE });
    joint_data.command_interfaces = command_interface_names;

    for (const auto& command_if : command_interface_names)
    {
      // Unsupported interface types warn once and skip.
      if (command_if != hardware_interface::HW_IF_POSITION && command_if != hardware_interface::HW_IF_VELOCITY &&
          command_if != hardware_interface::HW_IF_EFFORT && command_if != hardware_interface::HW_IF_TORQUE &&
          command_if != hardware_interface::HW_IF_FORCE)
      {
        RCLCPP_WARN(get_logger(), "Unsupported command interface '%s' for joint '%s'. Skipping it!", command_if.c_str(),
                    joint.name.c_str());
        continue;
      }

      // Apply the control mode to every MuJoCo actuator
      for (auto* actuator_it : joint_actuators)
      {
        const std::string actuator_name = mj_id2name(simulation_->model(), mjOBJ_ACTUATOR, actuator_it->mj_actuator_id);
        // If available, always default to position control at the start
        if (command_if == hardware_interface::HW_IF_POSITION)
        {
          // Position command interface
          // Direct control for position actuators; position PID required for velocity, motor, or custom actuators.

          if (actuator_it->actuator_type == ActuatorType::POSITION || actuator_it->actuator_type == ActuatorType::PLUGIN)
          {
            RCLCPP_INFO(get_logger(), "Using MuJoCo %s actuator for the joint : '%s'",
                        actuator_it->actuator_type == ActuatorType::PLUGIN ? "plugin (direct ctrl)" : "position",
                        actuator_name.c_str());
            // Direct position control enabled for position actuator
            actuator_it->is_position_control_enabled = true;
          }
          else if (actuator_it->actuator_type == ActuatorType::VELOCITY ||
                   actuator_it->actuator_type == ActuatorType::MOTOR ||
                   actuator_it->actuator_type == ActuatorType::CUSTOM)
          {
            if (actuator_it->has_pos_pid)
            {
              actuator_it->is_position_control_enabled = false;
              actuator_it->is_position_pid_control_enabled = true;

// just disabling for humble because the member variables are different. Could make a different one for humble if desired
#if !ROS_DISTRO_HUMBLE
              const auto gains = get_pid_gains(actuator_it->pos_pid);
              RCLCPP_INFO(get_logger(),
                          "Position control PID gains for joint %s : P=%.4f, I=%.4f, D=%.4f, Imax=%.4f, Imin=%.4f, "
                          "Umin=%.4f, Umax=%.4f, antiwindup_strategy=%s",
                          actuator_name.c_str(), gains.p_gain_, gains.i_gain_, gains.d_gain_,
                          gains.antiwindup_strat_.i_max, gains.antiwindup_strat_.i_min, gains.u_min_, gains.u_max_,
                          gains.antiwindup_strat_.to_string().c_str());
#endif
            }
            else
            {
              throw std::runtime_error("Position command interface for the joint : " + actuator_name +
                                       " is not supported with motor or custom actuator without defining the PIDs");
            }
          }
        }
        else if (command_if == hardware_interface::HW_IF_VELOCITY)
        {
          // Velocity command interface:
          // Direct control for velocity actuators; velocity PID required for motor or custom actuators.
          RCLCPP_ERROR_EXPRESSION(
              get_logger(), actuator_it->actuator_type == ActuatorType::POSITION,
              "Velocity command interface for the joint : %s is not supported with position actuator",
              actuator_name.c_str());
          if (actuator_it->actuator_type == ActuatorType::VELOCITY || actuator_it->actuator_type == ActuatorType::PLUGIN)
          {
            RCLCPP_INFO(get_logger(), "Using MuJoCo %s actuator for the joint : '%s'",
                        actuator_it->actuator_type == ActuatorType::PLUGIN ? "plugin (direct ctrl)" : "velocity",
                        actuator_name.c_str());
            // Direct velocity control enabled for velocity actuator
            actuator_it->is_velocity_control_enabled = true;
          }
          else if (actuator_it->actuator_type == ActuatorType::MOTOR ||
                   actuator_it->actuator_type == ActuatorType::CUSTOM)
          {
            if (actuator_it->has_vel_pid)
            {
              actuator_it->is_velocity_control_enabled = false;
              actuator_it->is_velocity_pid_control_enabled = true;
// just disabling for humble because the member variables are different. Could make a different one for humble if desired
#if !ROS_DISTRO_HUMBLE
              const auto gains = get_pid_gains(actuator_it->vel_pid);
              RCLCPP_INFO(get_logger(),
                          "Velocity control PID gains for joint %s : P=%.4f, I=%.4f, D=%.4f, Imax=%.4f, Imin=%.4f, "
                          "Umin=%.4f, Umax=%.4f, antiwindup_strategy=%s",
                          actuator_name.c_str(), gains.p_gain_, gains.i_gain_, gains.d_gain_,
                          gains.antiwindup_strat_.i_max, gains.antiwindup_strat_.i_min, gains.u_min_, gains.u_max_,
                          gains.antiwindup_strat_.to_string().c_str());
#endif
            }
            else
            {
              throw std::runtime_error("Velocity command interface for the joint : " + actuator_name +
                                       " is not supported with motor or custom actuator without defining the PIDs");
            }
          }
        }
        else if (command_if == hardware_interface::HW_IF_EFFORT || command_if == hardware_interface::HW_IF_TORQUE ||
                 command_if == hardware_interface::HW_IF_FORCE)
        {
          // Effort command interface:
          // Direct control for effort actuators; not supported for position or velocity actuators.
          RCLCPP_ERROR_EXPRESSION(
              get_logger(),
              actuator_it->actuator_type == ActuatorType::POSITION ||
                  actuator_it->actuator_type == ActuatorType::VELOCITY,
              "Effort command interface for the joint : %s is not supported with position or velocity actuator."
              "Skipping it.",
              actuator_name.c_str());
          if (actuator_it->actuator_type == ActuatorType::MOTOR || actuator_it->actuator_type == ActuatorType::CUSTOM ||
              actuator_it->actuator_type == ActuatorType::PLUGIN)
          {
            RCLCPP_INFO(get_logger(), "Using MuJoCo %s actuator for the joint : '%s'",
                        actuator_it->actuator_type == ActuatorType::PLUGIN ? "plugin (direct ctrl)" : "motor or custom",
                        actuator_name.c_str());
            // Direct effort control enabled for MOTOR or CUSTOM actuator
            actuator_it->is_effort_control_enabled = true;
          }
        }
      }
    }
    // A joint that declares command interfaces must end up with at least one controllable actuator mode enabled
    if (!command_interface_names.empty() && actuator_exists &&
        std::none_of(joint_actuators.begin(), joint_actuators.end(), [](const MuJoCoActuatorData* actuator) {
          return actuator->is_position_control_enabled || actuator->is_velocity_control_enabled ||
                 actuator->is_effort_control_enabled || actuator->is_position_pid_control_enabled ||
                 actuator->is_velocity_pid_control_enabled;
        }))
    {
      throw std::runtime_error("Joint '" + joint.name +
                               "' has command interfaces defined but none are supported by its MuJoCo actuator(s)");
    }
  }
}

bool MujocoSystemInterface::register_transmissions(const hardware_interface::HardwareInfo& hardware_info)
{
  transmission_instances_.clear();
  exported_actuators_.clear();
  auto hardware_transmissions = hardware_info.transmissions;
  transmission_loader_ = std::make_unique<pluginlib::ClassLoader<transmission_interface::TransmissionLoader>>(
      "transmission_interface", "transmission_interface::TransmissionLoader");

  for (const auto& t_info : hardware_transmissions)
  {
    if (t_info.joints.empty() || t_info.actuators.empty())
    {
      RCLCPP_FATAL(get_logger(), "Transmission '%s' has no joints or actuators defined", t_info.name.c_str());
      return false;
    }

    // If the joints are not found as MuJoCo actuators, check the actuators of transmission
    bool all_transmission_actuators = true;
    for (const auto& tran_actuator_info : t_info.actuators)
    {
      RCLCPP_DEBUG(get_logger(), "Actuator name: %s", tran_actuator_info.name.c_str());

      if (get_actuator_id(tran_actuator_info.name, simulation_->model()) != -1)
      {
        RCLCPP_INFO(get_logger(), "Transmission actuator '%s' matches the MuJoCo actuator",
                    tran_actuator_info.name.c_str());
        all_transmission_actuators &= true;
      }
      else
      {
        RCLCPP_WARN(get_logger(), "Transmission actuator '%s' not found in MuJoCo model",
                    tran_actuator_info.name.c_str());
        all_transmission_actuators &= false;
      }
    }

    if (!all_transmission_actuators)
    {
      RCLCPP_ERROR(get_logger(),
                   "Not all transmission actuators and joints for transmission '%s' found as MuJoCo actuators. This "
                   "shouldn't happen.",
                   t_info.name.c_str());
      return false;
    }

    if (!transmission_loader_->isClassAvailable(t_info.type))
    {
      RCLCPP_FATAL(get_logger(), "Transmission '%s' of type '%s' not available", t_info.name.c_str(),
                   t_info.type.c_str());
      return false;
    }

    // command interfaces of the all joints of the same transmission must be the same (order is not important)
    const auto first_joint_command_interfaces = t_info.joints.front().command_interfaces;
    for (const auto& joint_info : t_info.joints)
    {
      const auto joint_hw_types = joint_info.command_interfaces;
      bool is_same = (joint_hw_types.size() == first_joint_command_interfaces.size()) &&
                     std::all_of(joint_hw_types.begin(), joint_hw_types.end(), [&](const std::string& hw_type) {
                       return std::find(first_joint_command_interfaces.begin(), first_joint_command_interfaces.end(),
                                        hw_type) != first_joint_command_interfaces.end();
                     });
      if (!is_same)
      {
        RCLCPP_FATAL(get_logger(),
                     "All joints of transmission '%s' must have the same command interfaces. Joint '%s' has different "
                     "interfaces than joint '%s'.",
                     t_info.name.c_str(), joint_info.name.c_str(), t_info.joints.front().name.c_str());
        return false;
      }
    }

    std::shared_ptr<transmission_interface::Transmission> transmission = nullptr;
    try
    {
      auto loader = transmission_loader_->createSharedInstance(t_info.type);
      transmission = loader->load(t_info);
    }
    catch (const std::exception& e)
    {
      RCLCPP_FATAL(get_logger(), "Caught exception when trying to create transmission loader of type %s : %s",
                   t_info.type.c_str(), e.what());
      return false;
    }

    // Create the joint_handles vector for each joint in the transmission
    std::vector<transmission_interface::JointHandle> joint_handles;
    RCLCPP_INFO(get_logger(), "Creating joint and actuator handles for transmission: %s", t_info.name.c_str());
    for (const auto& joint_info : t_info.joints)
    {
      RCLCPP_INFO(get_logger(), "\tCreating joint handle for joint: %s", joint_info.name.c_str());

      std::vector<std::string> joint_hw_types = joint_info.state_interfaces;
      mujoco_ros2_control::add_items(joint_hw_types, joint_info.command_interfaces);

      // Get the URDFJointData of the joint to set the control flags
      auto urdf_joint_it = std::find_if(urdf_joint_data_.begin(), urdf_joint_data_.end(),
                                        [&](const auto& js) { return js.name == joint_info.name; });
      if (urdf_joint_it == urdf_joint_data_.end())
      {
        RCLCPP_FATAL(get_logger(), "Joint '%s' not found in the URDF joint data", joint_info.name.c_str());
        return false;
      }

      for (const auto& hw_if : joint_hw_types)
      {
        double* passthrough = nullptr;
        if (hw_if == hardware_interface::HW_IF_POSITION)
        {
          passthrough = &(urdf_joint_it->position_interface.transmission_passthrough_);
        }
        else if (hw_if == hardware_interface::HW_IF_VELOCITY)
        {
          passthrough = &(urdf_joint_it->velocity_interface.transmission_passthrough_);
        }
        else if (hw_if == hardware_interface::HW_IF_EFFORT || hw_if == hardware_interface::HW_IF_TORQUE ||
                 hw_if == hardware_interface::HW_IF_FORCE)
        {
          passthrough = &(urdf_joint_it->effort_interface.transmission_passthrough_);
        }
        transmission_interface::JointHandle joint_handle(joint_info.name, hw_if, passthrough);
        joint_handles.push_back(joint_handle);
      }
    }

    // Create the actuator_handles vector for each actuator in the transmission
    std::vector<transmission_interface::ActuatorHandle> actuator_handles;
    for (const auto& tran_actuator_info : t_info.actuators)
    {
      RCLCPP_INFO(get_logger(), "\tCreating actuator handle for actuator: %s", tran_actuator_info.name.c_str());
      const std::vector<std::string> hw_types = { hardware_interface::HW_IF_POSITION,
                                                  hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_EFFORT,
                                                  hardware_interface::HW_IF_TORQUE, hardware_interface::HW_IF_FORCE };

      auto mujoco_actuator_it = std::find_if(mujoco_actuator_data_.begin(), mujoco_actuator_data_.end(),
                                             [&](const auto& ma) { return ma.joint_name == tran_actuator_info.name; });
      if (mujoco_actuator_it == mujoco_actuator_data_.end())
      {
        RCLCPP_FATAL(get_logger(), "Actuator '%s' not found in the MuJoCo actuator data",
                     tran_actuator_info.name.c_str());
        return false;
      }
      if (mujoco_actuator_it->actuator_type == ActuatorType::PASSIVE)
      {
        RCLCPP_FATAL(get_logger(), "Actuator '%s' is passive and cannot be used in a transmission",
                     tran_actuator_info.name.c_str());
        return false;
      }
      // With export_transmission_actuators, the actuator also gets interfaces of its own, once even if several
      // transmissions name it. Not one named like a joint (e.g. a 1:1 SimpleTransmission of a gripper): the joint
      // already exports that name, and the actuator stays reachable through it.
      if (export_transmission_actuators_ && joint_hw_info_.count(tran_actuator_info.name) == 0 &&
          std::find(exported_actuators_.begin(), exported_actuators_.end(), &*mujoco_actuator_it) ==
              exported_actuators_.end())
      {
        exported_actuators_.push_back(&*mujoco_actuator_it);
        RCLCPP_INFO(get_logger(), "\tExporting actuator '%s'", tran_actuator_info.name.c_str());
      }
      for (const auto& hw_if : hw_types)
      {
        double* passthrough = nullptr;
        if (hw_if == hardware_interface::HW_IF_POSITION)
        {
          passthrough = &(mujoco_actuator_it->position_interface.transmission_passthrough_);
        }
        else if (hw_if == hardware_interface::HW_IF_VELOCITY)
        {
          passthrough = &(mujoco_actuator_it->velocity_interface.transmission_passthrough_);
        }
        else if (hw_if == hardware_interface::HW_IF_EFFORT || hw_if == hardware_interface::HW_IF_TORQUE ||
                 hw_if == hardware_interface::HW_IF_FORCE)
        {
          passthrough = &(mujoco_actuator_it->effort_interface.transmission_passthrough_);
        }
        transmission_interface::ActuatorHandle actuator_handle(tran_actuator_info.name, hw_if, passthrough);
        actuator_handles.push_back(actuator_handle);
      }
    }

    try
    {
      transmission->configure(joint_handles, actuator_handles);
    }
    catch (const transmission_interface::TransmissionInterfaceException& exc)
    {
      RCLCPP_FATAL(get_logger(), "Error while configuring %s: %s", t_info.name.c_str(), exc.what());
      return false;
    }

    transmission_instances_.push_back(transmission);
  }
  RCLCPP_INFO_EXPRESSION(get_logger(), !transmission_instances_.empty(), "Registered %zu transmissions",
                         transmission_instances_.size());

  return true;
}

bool MujocoSystemInterface::initialize_initial_positions(const hardware_interface::HardwareInfo& /*hardware_info*/)
{
  if (override_mujoco_actuator_positions_)
  {
    // Transforms the actuators' state to the joint state interfaces
    actuator_state_to_joint_state();

    // Set the initial joint state as joint commands
    std::for_each(urdf_joint_data_.begin(), urdf_joint_data_.end(),
                  [](auto& joint_interface) { joint_interface.copy_state_to_command(); });
  }
  if (override_urdf_joint_positions_)
  {
    // Transforms the joints' command to the actuator command interfaces
    joint_command_to_actuator_command();

    // Set the initial actuator commands as actuator states
    std::for_each(mujoco_actuator_data_.begin(), mujoco_actuator_data_.end(),
                  [](auto& actuator_interface) { actuator_interface.copy_command_to_state(); });

    // Copy the initial joint state to the actuator state for the passive joints
    // If the actuator name and joint name is same (which is the case for non transmission joints), we need to copy
    // the state from actuator to joint here as there is no transmission instance to do that.
    for (auto& joint : urdf_joint_data_)
    {
      std::for_each(mujoco_actuator_data_.begin(), mujoco_actuator_data_.end(), [&](auto& actuator_interface) {
        if (actuator_interface.joint_name == joint.name && actuator_interface.actuator_type == ActuatorType::PASSIVE)
        {
          actuator_interface.position_interface.state_ = joint.position_interface.state_;
          actuator_interface.velocity_interface.state_ = joint.velocity_interface.state_;
          actuator_interface.effort_interface.state_ = joint.effort_interface.state_;
        }
      });
    }
  }
  return true;
}

void MujocoSystemInterface::register_sensors(const hardware_interface::HardwareInfo& hardware_info)
{
  for (size_t sensor_index = 0; sensor_index < hardware_info.sensors.size(); sensor_index++)
  {
    auto sensor = hardware_info.sensors.at(sensor_index);
    const std::string sensor_name = sensor.name;

    if (sensor.parameters.count(MUJOCO_TYPE_PARAM) == 0)
    {
      RCLCPP_INFO(get_logger(), "Not adding hardware interface for sensor in ros2_control xacro: '%s'",
                  sensor_name.c_str());
      continue;
    }
    const auto mujoco_type = sensor.parameters.at(MUJOCO_TYPE_PARAM);

    // If there is a specific sensor name provided we use that, otherwise we assume the MuJoCo model's
    // sensor is named identically to the ros2_control hardware interface's.
    std::string mujoco_sensor_name;
    if (sensor.parameters.count(MUJOCO_SENSOR_NAME_PARAM) == 0)
    {
      mujoco_sensor_name = sensor_name;
    }
    else
    {
      mujoco_sensor_name = sensor.parameters.at(MUJOCO_SENSOR_NAME_PARAM);
    }

    RCLCPP_INFO(get_logger(), "Adding sensor named: '%s', of type: '%s', mapping to the MJCF sensor: '%s'",
                sensor_name.c_str(), mujoco_type.c_str(), mujoco_sensor_name.c_str());

    // Add to the sensor hw information map
    sensors_hw_info_[sensor_name].push_back(sensor);

    if (mujoco_type == MUJOCO_TYPE_FTS)
    {
      FTSensorData sensor_data;
      sensor_data.name = sensor_name;
      sensor_data.force.name = mujoco_sensor_name + get_hardware_parameter_or("force_mjcf_suffix", "_force");
      sensor_data.torque.name = mujoco_sensor_name + get_hardware_parameter_or("torque_mjcf_suffix", "_torque");

      int force_sensor_id = mj_name2id(simulation_->model(), mjOBJ_SENSOR, sensor_data.force.name.c_str());
      int torque_sensor_id = mj_name2id(simulation_->model(), mjOBJ_SENSOR, sensor_data.torque.name.c_str());

      if (force_sensor_id == -1 || torque_sensor_id == -1)
      {
        RCLCPP_ERROR(get_logger(), "Failed to find force/torque sensor in MuJoCo model, sensor name: '%s'",
                     sensor.name.c_str());
        continue;
      }

      sensor_data.force.mj_sensor_index = simulation_->model()->sensor_adr[force_sensor_id];
      sensor_data.torque.mj_sensor_index = simulation_->model()->sensor_adr[torque_sensor_id];

      // Noise magnitude sourced from the MJCF sensors' own `noise` attribute; see register_sensors() doc.
      sensor_data.force_noise_stddev = simulation_->model()->sensor_noise[force_sensor_id];
      sensor_data.torque_noise_stddev = simulation_->model()->sensor_noise[torque_sensor_id];
      sensor_data.noise.distribution = get_noise_distribution(sensor);
      sensor_data.update_rate.period = get_sensor_update_period(
          sensor, get_mjcf_sensor_interval(simulation_->model(), { force_sensor_id, torque_sensor_id }));

      log_sensor_components_noise(get_logger(), sensor_data.noise.distribution,
                                  { { sensor_data.force.name, sensor_data.force_noise_stddev },
                                    { sensor_data.torque.name, sensor_data.torque_noise_stddev } });

      ft_sensor_data_.push_back(sensor_data);
    }
    else if (mujoco_type == MUJOCO_TYPE_IMU)
    {
      IMUSensorData sensor_data;
      sensor_data.name = sensor_name;
      sensor_data.orientation.name = mujoco_sensor_name + get_hardware_parameter_or("orientation_mjcf_suffix", "_quat");
      sensor_data.angular_velocity.name =
          mujoco_sensor_name + get_hardware_parameter_or("angular_velocity_mjcf_suffix", "_gyro");
      sensor_data.linear_acceleration.name =
          mujoco_sensor_name + get_hardware_parameter_or("linear_acceleration_mjcf_suffix", "_accel");

      // Initialize to all zeros as we do not use these yet.
      sensor_data.orientation_covariance.resize(9, 0.0);
      sensor_data.angular_velocity_covariance.resize(9, 0.0);
      sensor_data.linear_acceleration_covariance.resize(9, 0.0);

      const int quat_id = mj_name2id(simulation_->model(), mjOBJ_SENSOR, sensor_data.orientation.name.c_str());
      const int gyro_id = mj_name2id(simulation_->model(), mjOBJ_SENSOR, sensor_data.angular_velocity.name.c_str());
      const int accel_id = mj_name2id(simulation_->model(), mjOBJ_SENSOR, sensor_data.linear_acceleration.name.c_str());

      RCLCPP_ERROR_EXPRESSION(get_logger(), quat_id == -1, "Failed to find IMU sensor '%s' in MuJoCo model",
                              sensor_data.orientation.name.c_str());

      RCLCPP_ERROR_EXPRESSION(get_logger(), gyro_id == -1, "Failed to find IMU sensor '%s' in MuJoCo model",
                              sensor_data.angular_velocity.name.c_str());

      RCLCPP_ERROR_EXPRESSION(get_logger(), accel_id == -1, "Failed to find IMU sensor '%s' in MuJoCo model",
                              sensor_data.linear_acceleration.name.c_str());

      if (quat_id == -1 || gyro_id == -1 || accel_id == -1)
      {
        continue;
      }

      sensor_data.orientation.mj_sensor_index = simulation_->model()->sensor_adr[quat_id];
      sensor_data.angular_velocity.mj_sensor_index = simulation_->model()->sensor_adr[gyro_id];
      sensor_data.linear_acceleration.mj_sensor_index = simulation_->model()->sensor_adr[accel_id];

      // Noise magnitude sourced from the MJCF sensors' own `noise` attribute; see register_sensors() doc.
      sensor_data.orientation_noise_stddev = simulation_->model()->sensor_noise[quat_id];
      sensor_data.angular_velocity_noise_stddev = simulation_->model()->sensor_noise[gyro_id];
      sensor_data.linear_acceleration_noise_stddev = simulation_->model()->sensor_noise[accel_id];
      sensor_data.noise.distribution = get_noise_distribution(sensor);
      sensor_data.update_rate.period = get_sensor_update_period(
          sensor, get_mjcf_sensor_interval(simulation_->model(), { quat_id, gyro_id, accel_id }));

      log_sensor_components_noise(
          get_logger(), sensor_data.noise.distribution,
          { { sensor_data.orientation.name, sensor_data.orientation_noise_stddev },
            { sensor_data.angular_velocity.name, sensor_data.angular_velocity_noise_stddev },
            { sensor_data.linear_acceleration.name, sensor_data.linear_acceleration_noise_stddev } });

      // Surface the configured noise as diagonal covariance for consumers that expect an uncertainty
      // estimate (off-diagonal terms stay 0, i.e. axes are assumed independent). Stays all-zero, as before
      // noise support existed, when the corresponding *_noise_stddev is left at its 0 default.
      set_diagonal_covariance(sensor_data.orientation_covariance, sensor_data.orientation_noise_stddev);
      set_diagonal_covariance(sensor_data.angular_velocity_covariance, sensor_data.angular_velocity_noise_stddev);
      set_diagonal_covariance(sensor_data.linear_acceleration_covariance, sensor_data.linear_acceleration_noise_stddev);

      imu_sensor_data_.push_back(sensor_data);
    }
    else if (mujoco_type == MUJOCO_TYPE_POSE)
    {
      SitePoseData sensor_data;
      sensor_data.name = sensor_name;
      sensor_data.position.name = mujoco_sensor_name + get_hardware_parameter_or("position_mjcf_suffix", "_pos");
      sensor_data.orientation.name = mujoco_sensor_name + get_hardware_parameter_or("orientation_mjcf_suffix", "_quat");

      const int pos_id = mj_name2id(simulation_->model(), mjOBJ_SENSOR, sensor_data.position.name.c_str());
      const int quat_id = mj_name2id(simulation_->model(), mjOBJ_SENSOR, sensor_data.orientation.name.c_str());

      if ((pos_id == -1) || (simulation_->model()->sensor_type[pos_id] != mjSENS_FRAMEPOS))
      {
        RCLCPP_ERROR(get_logger(), "Failed to find 'framepos' sensor '%s' in MuJoCo model",
                     sensor_data.position.name.c_str());
        continue;
      }

      if ((quat_id == -1) || (simulation_->model()->sensor_type[quat_id] != mjSENS_FRAMEQUAT))
      {
        RCLCPP_ERROR(get_logger(), "Failed to find 'framequat' sensor '%s' in MuJoCo model",
                     sensor_data.orientation.name.c_str());
        continue;
      }

      sensor_data.position.mj_sensor_index = simulation_->model()->sensor_adr[pos_id];
      sensor_data.orientation.mj_sensor_index = simulation_->model()->sensor_adr[quat_id];

      // Noise magnitude sourced from the MJCF sensors' own `noise` attribute; see register_sensors() doc.
      sensor_data.position_noise_stddev = simulation_->model()->sensor_noise[pos_id];
      sensor_data.orientation_noise_stddev = simulation_->model()->sensor_noise[quat_id];
      sensor_data.noise.distribution = get_noise_distribution(sensor);
      sensor_data.update_rate.period =
          get_sensor_update_period(sensor, get_mjcf_sensor_interval(simulation_->model(), { pos_id, quat_id }));

      log_sensor_components_noise(get_logger(), sensor_data.noise.distribution,
                                  { { sensor_data.position.name, sensor_data.position_noise_stddev },
                                    { sensor_data.orientation.name, sensor_data.orientation_noise_stddev } });

      pose_sensor_data_.push_back(sensor_data);
    }
    else if (mujoco_type == MUJOCO_TYPE_MAGNETOMETER)
    {
      MagnetometerSensorData sensor_data;
      sensor_data.name = sensor_name;
      sensor_data.magnetic_field.name = mujoco_sensor_name;

      const int magnetometer_id =
          mj_name2id(simulation_->model(), mjOBJ_SENSOR, sensor_data.magnetic_field.name.c_str());

      if ((magnetometer_id == -1) || (simulation_->model()->sensor_type[magnetometer_id] != mjSENS_MAGNETOMETER))
      {
        RCLCPP_ERROR(get_logger(), "Failed to find 'magnetometer' sensor '%s' in MuJoCo model",
                     sensor_data.magnetic_field.name.c_str());
        continue;
      }

      sensor_data.magnetic_field.mj_sensor_index = simulation_->model()->sensor_adr[magnetometer_id];

      // Noise magnitude sourced from the MJCF sensor's own `noise` attribute; see register_sensors() doc.
      sensor_data.magnetic_field_noise_stddev = simulation_->model()->sensor_noise[magnetometer_id];
      sensor_data.noise.distribution = get_noise_distribution(sensor);
      sensor_data.update_rate.period =
          get_sensor_update_period(sensor, get_mjcf_sensor_interval(simulation_->model(), { magnetometer_id }));

      log_sensor_components_noise(get_logger(), sensor_data.noise.distribution,
                                  { { sensor_data.magnetic_field.name, sensor_data.magnetic_field_noise_stddev } });

      magnetometer_sensor_data_.push_back(sensor_data);
    }
    else
    {
      RCLCPP_ERROR(get_logger(), "Invalid mujoco_type passed to the MuJoCo hardware interface: '%s'",
                   mujoco_type.c_str());
    }
  }
}

bool MujocoSystemInterface::set_override_start_positions(const std::string& override_start_position_file)
{
  tinyxml2::XMLDocument doc;
  if (doc.LoadFile(override_start_position_file.c_str()) != tinyxml2::XML_SUCCESS)
  {
    RCLCPP_ERROR(get_logger(), "Failed to load override start position file : '%s'.",
                 override_start_position_file.c_str());
    return false;
  }

  // get the <key> element
  tinyxml2::XMLElement* keyElem = doc.FirstChildElement("key");
  if (!keyElem)
  {
    RCLCPP_ERROR(get_logger(), "<key> element not found in override start position file.");
    return false;
  }

  auto parseAttr = [&](tinyxml2::XMLElement* elem, const char* attrName) -> std::vector<double> {
    std::vector<double> result;

    const char* text = elem->Attribute(attrName);
    if (!text)
    {
      RCLCPP_ERROR(get_logger(), "Attribute '%s' not found in override start position file.", attrName);
      return result;  // return empty vector
    }

    std::stringstream ss(text);
    double v;
    while (ss >> v)
    {
      result.push_back(v);
    }

    return result;
  };

  std::vector<double> qpos = parseAttr(keyElem, "qpos");
  std::vector<double> qvel = parseAttr(keyElem, "qvel");
  std::vector<double> ctrl = parseAttr(keyElem, "ctrl");

  // we already put out an error message saying that it couldn't load specific things, so we don't need to say anything else
  if (qpos.empty() || qvel.empty() || ctrl.empty())
  {
    return false;
  }

  if ((qpos.size() != static_cast<size_t>(simulation_->model()->nq)) ||
      (qvel.size() != static_cast<size_t>(simulation_->model()->nv)) ||
      (ctrl.size() != static_cast<size_t>(simulation_->model()->nu)))
  {
    RCLCPP_ERROR(get_logger(),
                 "Mismatch in data types in override starting positions. Numbers are:\n\t"
                 "qpos size in file: %zu, qpos size in model: %ld\n\t"
                 "qvel size in file: %zu, qvel size in model: %ld\n\t"
                 "ctrl size in file: %zu, ctrl size in model: %ld",
                 qpos.size(), static_cast<long>(simulation_->model()->nq), qvel.size(),
                 static_cast<long>(simulation_->model()->nv), ctrl.size(), static_cast<long>(simulation_->model()->nu));
    return false;
  }

  // copy data from the input information into the simulation_->data() object
  std::copy(qpos.begin(), qpos.end(), simulation_->data()->qpos);
  std::copy(qvel.begin(), qvel.end(), simulation_->data()->qvel);
  std::copy(ctrl.begin(), ctrl.end(), simulation_->data()->ctrl);

  return true;
}

void MujocoSystemInterface::set_initial_pose()
{
  for (auto& actuator : mujoco_actuator_data_)
  {
    // Check if the actuator data is finite before setting it. This check is needed if the MuJoCo model has more passive
    // joints, than those exported/used in ros2_control, then the state_ variables will be left as NaN. So, better to
    // leave it to the MuJoCo model's default initial position.
    if (std::isfinite(actuator.position_interface.state_))
    {
      simulation_->data()->qpos[actuator.mj_pos_adr] = actuator.position_interface.state_;
    }
    else
    {
      RCLCPP_WARN_EXPRESSION(
          get_logger(), actuator.actuator_type != ActuatorType::PASSIVE,
          "Actuator '%s' position state is not finite. Leaving it to the MuJoCo model's default initial position.",
          actuator.joint_name.c_str());
    }
    if (actuator.is_position_control_enabled)
    {
      simulation_->data()->ctrl[actuator.mj_actuator_id] = actuator.position_interface.state_;
    }
    else if (actuator.is_velocity_control_enabled)
    {
      simulation_->data()->ctrl[actuator.mj_actuator_id] = actuator.velocity_interface.state_;
    }
    else if (actuator.is_effort_control_enabled)
    {
      simulation_->data()->ctrl[actuator.mj_actuator_id] = actuator.effort_interface.state_;
    }
  }

  // Copy into the control data for reads
  simulation_->copy_physics_data(mj_data_control_);
}

void MujocoSystemInterface::reset_simulation_state(bool /*fill_initial_state*/)
{
  /// @note This method assumes sim_mutex_ is already held by the caller

  // Copy to control data for reads - this ensures the physics loop uses the reset state
  simulation_->copy_physics_data(mj_data_control_);

  // Reset command interfaces to initial position commands
  for (auto& actuator : mujoco_actuator_data_)
  {
    actuator.position_interface.state_ = simulation_->data()->qpos[actuator.mj_pos_adr];
    actuator.velocity_interface.state_ = simulation_->data()->qvel[actuator.mj_vel_adr];
    actuator.effort_interface.state_ = 0.0;

    // Reset PID internal state
    if (actuator.pos_pid)
    {
      actuator.pos_pid->reset();
    }
    if (actuator.vel_pid)
    {
      actuator.vel_pid->reset();
    }

    if (actuator.actuator_type != ActuatorType::PASSIVE)
    {
      // PLUGIN actuators keep the mode selected from their declared command interface.
      if (actuator.actuator_type != ActuatorType::PLUGIN)
      {
        actuator.is_position_pid_control_enabled = actuator.has_pos_pid;
        actuator.is_position_control_enabled =
            !actuator.has_pos_pid && actuator.actuator_type == ActuatorType::POSITION;
        actuator.is_velocity_pid_control_enabled = !actuator.has_pos_pid && actuator.has_vel_pid;
        actuator.is_velocity_control_enabled =
            !actuator.has_pos_pid && !actuator.has_vel_pid && actuator.actuator_type == ActuatorType::VELOCITY;
        actuator.is_effort_control_enabled =
            !actuator.has_pos_pid && !actuator.has_vel_pid &&
            (actuator.actuator_type == ActuatorType::MOTOR || actuator.actuator_type == ActuatorType::CUSTOM);
      }

      // Set command to initial position to maintain position control at reset position
      actuator.position_interface.command_ = actuator.position_interface.state_;
      actuator.velocity_interface.command_ = 0.0;
      actuator.effort_interface.command_ = 0.0;

      // Also update the ctrl buffer in mj_data_control_ which is used by the physics loop
      if (actuator.is_position_control_enabled && actuator.mj_actuator_id >= 0)
      {
        mj_data_control_->ctrl[actuator.mj_actuator_id] = actuator.position_interface.state_;
      }
    }
  }

  // Update URDF joint states from actuator states
  actuator_state_to_joint_state();

  // Set joint commands to current state (maintaining position control)
  for (auto& joint : urdf_joint_data_)
  {
    joint.position_interface.command_ = joint.position_interface.state_;
    joint.velocity_interface.command_ = 0.0;
    joint.effort_interface.command_ = 0.0;
  }

#if !ROS_DISTRO_HUMBLE
  // Push the reset state_/command_ doubles into their handles; block on the command push since
  // this runs off the physics thread and a missed update here would stick until the next write.
  push_bindings_to_interfaces(state_bindings_, /*wait_for_lock=*/false);
  push_bindings_to_interfaces(command_bindings_, /*wait_for_lock=*/true);
#endif

  // Notify plugins: they own runtime state that the world reset has invalidated.
  // eq_active has already been restored to MJCF defaults.
  for (auto& plugin : plugin_instances_)
  {
    plugin->on_reset(simulation_->data());
  }
}

void MujocoSystemInterface::get_model(mjModel*& dest)
{
  simulation_->copy_physics_model(dest);
}

void MujocoSystemInterface::get_data(mjData*& dest)
{
  simulation_->copy_physics_data(dest);
}

void MujocoSystemInterface::set_data(mjData* mj_data)
{
  simulation_->overwrite_physics_data(mj_data);
}

rclcpp::Logger MujocoSystemInterface::get_logger() const
{
  return logger_;
}

std::optional<std::string> MujocoSystemInterface::get_hardware_parameter(const std::string& key) const
{
  // ROS parameters on the simulator node take precedence over the URDF <hardware><param> tags.
  if (mujoco_node_ && mujoco_node_->has_parameter(key))
  {
    return mujoco_node_->get_parameter(key).value_to_string();
  }
  const auto& params = get_hardware_info().hardware_parameters;
  if (auto it = params.find(key); it != params.end())
  {
    return it->second;
  }
  return std::nullopt;
}

std::string MujocoSystemInterface::get_hardware_parameter_or(const std::string& key,
                                                             const std::string& default_value) const
{
  return get_hardware_parameter(key).value_or(default_value);
}

rclcpp::Node::SharedPtr MujocoSystemInterface::get_node() const
{
  return mujoco_node_;
}

void MujocoSystemInterface::load_mujoco_plugins()
{
  try
  {
    plugin_loader_ = std::make_unique<pluginlib::ClassLoader<mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase>>(
        "mujoco_ros2_control_plugins", "mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase");

    // Get list of plugins from parameter (if specified)
    const std::string mujoco_plugins_param_prefix = "mujoco_plugins";
    std::vector<std::string> plugins_ns;
    const auto list_parameters = get_node()->list_parameters({ mujoco_plugins_param_prefix }, 0u);
    const auto init_position = mujoco_plugins_param_prefix.size() + 1;  // +1 for the dot
    for (const auto& param : list_parameters.names)
    {
      // find the plugin key: after 'mujoco_plugins.', and before the next '.'
      const auto plugin_key = param.substr(init_position, param.find_first_of('.', init_position) - init_position);
      // Add the plugin to the set of unique values
      if (std::find(plugins_ns.begin(), plugins_ns.end(), plugin_key) == plugins_ns.end())
      {
        plugins_ns.push_back(plugin_key);
      }
    }
    RCLCPP_INFO_EXPRESSION(get_logger(), plugins_ns.empty(), "No 'mujoco_plugins' parameter found!");
    RCLCPP_INFO_EXPRESSION(get_logger(), !plugins_ns.empty(),
                           "Found 'mujoco_plugins' parameter with the following plugins: %s",
                           fmt::format("{}", fmt::join(plugins_ns, ", ")).c_str());

    // Load and initialize each plugin
    for (const auto& plugin_name : plugins_ns)
    {
      try
      {
        const std::string plugin_type_param = mujoco_plugins_param_prefix + "." + plugin_name + ".type";
        if (!get_node()->has_parameter(plugin_type_param))
        {
          RCLCPP_WARN(get_logger(), "Plugin parameter '%s' not found, skipping plugin.", plugin_type_param.c_str());
          continue;
        }
        const std::string plugin_type = get_node()->get_parameter(plugin_type_param).as_string();
        auto plugin = plugin_loader_->createSharedInstance(plugin_type);
        if (plugin->init(get_node()->create_sub_node(plugin_name), simulation_->model(), simulation_->data()))
        {
          plugin_instances_.push_back(plugin);
          RCLCPP_INFO(get_logger(), "Successfully loaded and initialized plugin: %s", plugin_name.c_str());
        }
        else
        {
          RCLCPP_ERROR(get_logger(), "Failed to initialize plugin: %s of type: %s", plugin_name.c_str(),
                       plugin_type.c_str());
          throw std::runtime_error("Failed to initialize plugin: " + plugin_name + " of type: " + plugin_type);
        }
      }
      catch (const pluginlib::PluginlibException& ex)
      {
        RCLCPP_ERROR(get_logger(), "Failed to load plugin '%s': %s", plugin_name.c_str(), ex.what());
        throw;  // re-throw to be caught by the outer catch block
      }
    }

    // Support for legacy methods of loading cameras and lidar.
    // TODO: Delete when camera and lidar configuration through xacro is fully deprecated.
    load_legacy_cameras(plugins_ns);
    load_legacy_lidar(plugins_ns);
  }
  catch (const pluginlib::PluginlibException& ex)
  {
    RCLCPP_ERROR(get_logger(), "Failed to create plugin loader: %s", ex.what());
  }

  if (!plugin_instances_.empty())
  {
    mj_data_read_ = mj_makeData(simulation_->model());
  }

  // Connect plugin pre-step callbacks directly to the physics simulation.
  simulation_->set_pre_step_callback([this](mjData* data) {
    for (auto& plugin : plugin_instances_)
    {
      plugin->pre_step(data);
    }
  });
}

///
/// Functions added to support migration of cameras and lidars to plugins, and out of the core hardware interface.
/// TODO: Delete these once camera / lidar configuration through xacro is fully deprecated.
///

bool MujocoSystemInterface::auto_register_plugin_if_needed(const std::string& plugin_type, const std::string& plugin_ns,
                                                           const std::vector<std::string>& loaded_plugins)
{
  const std::string mujoco_plugins_param_prefix = "mujoco_plugins";
  bool already_loaded = std::any_of(loaded_plugins.begin(), loaded_plugins.end(), [&](const std::string& ns) {
    const std::string type_param = mujoco_plugins_param_prefix + "." + ns + ".type";
    return get_node()->has_parameter(type_param) && get_node()->get_parameter(type_param).as_string() == plugin_type;
  });

  // Nothing to do if it has already been loaded
  if (already_loaded)
  {
    return false;
  }

  try
  {
    auto plugin = plugin_loader_->createSharedInstance(plugin_type);
    if (plugin->init(get_node()->create_sub_node(plugin_ns), simulation_->model(), simulation_->data()))
    {
      plugin_instances_.push_back(plugin);
      RCLCPP_INFO(get_logger(), "Auto-registered plugin: %s", plugin_type.c_str());
    }
    else
    {
      RCLCPP_WARN(get_logger(), "Failed to initialize auto-registered plugin: %s", plugin_type.c_str());
    }
  }
  catch (const pluginlib::PluginlibException& ex)
  {
    RCLCPP_WARN(get_logger(), "Failed to auto-register plugin %s: %s", plugin_type.c_str(), ex.what());
  }

  return true;
}

void MujocoSystemInterface::load_legacy_cameras(const std::vector<std::string>& plugins_ns)
{
  // For now we are manually checking for cameras in the sim, then loading the CameraPlugin
  // if it has not already been configured.
  if (simulation_->model()->ncam == 0)
  {
    return;
  }

  // Users using an alternative plugin to the existing CameraPlugin can explicitly set this to avoid plugin
  // registration when they don't want it.
  const bool auto_cameras = hardware_interface::parse_bool(get_hardware_parameter_or("auto_register_cameras", "true"));
  if (!auto_cameras)
  {
    return;
  }

  // Parse and inject legacy parameters into the node before we initialize
  const std::string prefix = "mujoco_plugins.mujoco_camera_plugin.";
  const double camera_publish_rate = std::stod(get_hardware_parameter_or("camera_publish_rate", "5.0"));
  if (!get_node()->has_parameter(prefix + "camera_publish_rate"))
  {
    get_node()->declare_parameter(prefix + "camera_publish_rate", camera_publish_rate);
  }

  for (int i = 0; i < simulation_->model()->ncam; ++i)
  {
    const char* cam_name = simulation_->model()->names + simulation_->model()->name_camadr[i];
    const auto sensor_info = get_sensor_from_info(get_hardware_info(), cam_name);
    if (!sensor_info.has_value())
    {
      continue;
    }

    // Helper function to declare and set legacy params
    const auto& params = sensor_info.value().parameters;
    const std::string ns = prefix + cam_name + ".";
    auto set = [&](const std::string& key, const std::string& def) {
      if (!get_node()->has_parameter(ns + key))
      {
        auto it = params.find(key);
        get_node()->declare_parameter(ns + key, it != params.end() ? it->second : def);
      }
    };

    set("frame_name", std::string(cam_name) + "_frame");
    set("info_topic", std::string(cam_name) + "/camera_info");
    set("image_topic", std::string(cam_name) + "/color");
    set("depth_topic", std::string(cam_name) + "/depth");
  }

  if (auto_register_plugin_if_needed("mujoco_ros2_control_plugins/CameraPlugin", "mujoco_camera_plugin", plugins_ns))
  {
    RCLCPP_WARN(get_logger(),
                "\nCamera publishing is being auto-configured because cameras were found in the MuJoCo model but "
                "no CameraPlugin was explicitly configured!\n"
                "This automatic behavior is deprecated and will be removed in a future release.\n"
                "To silence this warning, either:\n"
                "  1. Add a CameraPlugin entry to your mujoco_plugins YAML config, or\n"
                "  2. Set the hardware parameter 'auto_register_cameras' to 'false' to disable auto-registration.\n"
                "For more information refer to the CameraPlugin documentation in mujoco_ros2_control_plugins.\n");
  }
}

void MujocoSystemInterface::load_legacy_lidar(const std::vector<std::string>& plugins_ns)
{
  // Check if any rangefinder sensors have legacy ros2_control xacro for lidar. Unlike cameras,
  // lidar sensors required xacro entries, so if none exist there's nothing to do.
  std::set<std::string> legacy_lidars;
  for (int i = 0; i < simulation_->model()->nsensor; ++i)
  {
    if (simulation_->model()->sensor_type[i] != mjtSensor::mjSENS_RANGEFINDER)
    {
      continue;
    }
    const auto name = mj_id2name(simulation_->model(), mjtObj::mjOBJ_SENSOR, i);
    if (!name)
    {
      continue;
    }
    const auto split = std::string(name).find_last_of("-");
    if (split == std::string::npos)
    {
      continue;
    }
    const auto lidar_name = std::string(name).substr(0, split);
    if (!legacy_lidars.count(lidar_name) && get_sensor_from_info(get_hardware_info(), lidar_name).has_value())
    {
      legacy_lidars.insert(lidar_name);
    }
  }

  if (legacy_lidars.empty())
  {
    return;
  }

  // Parse and inject legacy parameters into the node before we initialize
  const std::string prefix = "mujoco_plugins.rangefinder_lidar_plugin.";
  const double publish_rate = std::stod(get_hardware_parameter_or("lidar_publish_rate", "5.0"));
  if (!get_node()->has_parameter(prefix + "publish_rate"))
  {
    get_node()->declare_parameter(prefix + "publish_rate", publish_rate);
  }

  for (const auto& lidar_name : legacy_lidars)
  {
    const auto sensor_info = get_sensor_from_info(get_hardware_info(), lidar_name);
    const auto& params = sensor_info.value().parameters;
    const std::string ns = prefix + lidar_name + ".";

    // Required params
    if (auto it = params.find("frame_name"); it != params.end() && !get_node()->has_parameter(ns + "frame_name"))
      get_node()->declare_parameter(ns + "frame_name", it->second);
    if (auto it = params.find("min_angle"); it != params.end() && !get_node()->has_parameter(ns + "min_angle"))
      get_node()->declare_parameter(ns + "min_angle", std::stod(it->second));
    if (auto it = params.find("max_angle"); it != params.end() && !get_node()->has_parameter(ns + "max_angle"))
      get_node()->declare_parameter(ns + "max_angle", std::stod(it->second));
    if (auto it = params.find("angle_increment");
        it != params.end() && !get_node()->has_parameter(ns + "angle_increment"))
      get_node()->declare_parameter(ns + "angle_increment", std::stod(it->second));

    // Optional params
    if (auto it = params.find("range_min"); it != params.end() && !get_node()->has_parameter(ns + "range_min"))
      get_node()->declare_parameter(ns + "range_min", std::stod(it->second));
    if (auto it = params.find("range_max"); it != params.end() && !get_node()->has_parameter(ns + "range_max"))
      get_node()->declare_parameter(ns + "range_max", std::stod(it->second));
    if (auto it = params.find("laserscan_topic");
        it != params.end() && !get_node()->has_parameter(ns + "laserscan_topic"))
      get_node()->declare_parameter(ns + "laserscan_topic", it->second);
  }

  if (auto_register_plugin_if_needed("mujoco_ros2_control_plugins/RangefinderLidarPlugin", "rangefinder_lidar_plugin",
                                     plugins_ns))
  {
    RCLCPP_WARN(get_logger(), "\nRangefinder based lidar sensors were automatically added due to existing "
                              "ros2_control xacro config. Both these sensors and configuration mechanisms "
                              "have been deprecated!\n"
                              "Users should migrate to using one of the updated Lidar plugins as noted in the "
                              "`mujoco_ros2_control_plugins` package.\n"
                              "Refer to the documentation for more details.\n");
  }
}

}  // namespace mujoco_ros2_control

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(mujoco_ros2_control::MujocoSystemInterface, hardware_interface::SystemInterface);
