// Copyright 2026 PAL Robotics S.L.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <memory>
#include <sstream>  // Humble's transmission_interface/accessor.hpp uses std::stringstream without including it
#include <stdexcept>
#include <string>
#include <vector>

#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <transmission_interface/accessor.hpp>
#include <transmission_interface/handle.hpp>
#include <transmission_interface/transmission.hpp>
#include <transmission_interface/transmission_loader.hpp>

namespace mujoco_ros2_control_tests
{

/**
 * @brief Test transmission: one joint measured relative to a reference actuator that it only reads.
 *
 * joint = driven - reference. The reference actuator is commanded through another transmission, so
 * joint_to_actuator() only writes the driven actuator, and the reference is meant to be declared read_only.
 * Only effort commands are forwarded: the test fixture commands relative_joint in effort.
 */
class RelativeTransmission : public transmission_interface::Transmission
{
public:
  RelativeTransmission(std::string joint_name, std::string driven_name, std::string reference_name)
    : joint_name_(std::move(joint_name))
    , driven_name_(std::move(driven_name))
    , reference_name_(std::move(reference_name))
  {
  }

  void configure(const std::vector<transmission_interface::JointHandle>& joint_handles,
                 const std::vector<transmission_interface::ActuatorHandle>& actuator_handles) override
  {
    joint_position_ = find_handle(joint_handles, joint_name_, hardware_interface::HW_IF_POSITION);
    joint_velocity_ = find_handle(joint_handles, joint_name_, hardware_interface::HW_IF_VELOCITY);
    joint_effort_ = find_handle(joint_handles, joint_name_, hardware_interface::HW_IF_EFFORT);
    driven_position_ = find_handle(actuator_handles, driven_name_, hardware_interface::HW_IF_POSITION);
    driven_velocity_ = find_handle(actuator_handles, driven_name_, hardware_interface::HW_IF_VELOCITY);
    driven_effort_ = find_handle(actuator_handles, driven_name_, hardware_interface::HW_IF_EFFORT);
    reference_position_ = find_handle(actuator_handles, reference_name_, hardware_interface::HW_IF_POSITION);
    reference_velocity_ = find_handle(actuator_handles, reference_name_, hardware_interface::HW_IF_VELOCITY);
  }

  void actuator_to_joint() override
  {
    joint_position_.set_value(driven_position_.get_value() - reference_position_.get_value());
    joint_velocity_.set_value(driven_velocity_.get_value() - reference_velocity_.get_value());
    joint_effort_.set_value(driven_effort_.get_value());
  }

  void joint_to_actuator() override
  {
    driven_effort_.set_value(joint_effort_.get_value());
  }

  std::size_t num_actuators() const override
  {
    return 2;
  }

  std::size_t num_joints() const override
  {
    return 1;
  }

private:
  template <typename HandleT>
  static HandleT find_handle(const std::vector<HandleT>& handles, const std::string& name,
                             const std::string& interface_name)
  {
    const auto found = transmission_interface::get_ordered_handles(handles, { name }, interface_name);
    if (found.empty())
    {
      throw std::runtime_error("RelativeTransmission: no '" + interface_name + "' handle for '" + name + "'");
    }
    return found.front();
  }

  std::string joint_name_;
  std::string driven_name_;
  std::string reference_name_;

  transmission_interface::JointHandle joint_position_ = { "", "", nullptr };
  transmission_interface::JointHandle joint_velocity_ = { "", "", nullptr };
  transmission_interface::JointHandle joint_effort_ = { "", "", nullptr };
  transmission_interface::ActuatorHandle driven_position_ = { "", "", nullptr };
  transmission_interface::ActuatorHandle driven_velocity_ = { "", "", nullptr };
  transmission_interface::ActuatorHandle driven_effort_ = { "", "", nullptr };
  transmission_interface::ActuatorHandle reference_position_ = { "", "", nullptr };
  transmission_interface::ActuatorHandle reference_velocity_ = { "", "", nullptr };
};

/// Expects one joint and two actuators, with roles "driven" and "reference".
class RelativeTransmissionLoader : public transmission_interface::TransmissionLoader
{
public:
  std::shared_ptr<transmission_interface::Transmission>
  load(const hardware_interface::TransmissionInfo& transmission_info) override
  {
    auto actuator_with_role = [&transmission_info](const std::string& role) {
      const auto it =
          std::find_if(transmission_info.actuators.begin(), transmission_info.actuators.end(),
                       [&role](const hardware_interface::ActuatorInfo& actuator) { return actuator.role == role; });
      if (it == transmission_info.actuators.end())
      {
        throw std::runtime_error("RelativeTransmission '" + transmission_info.name + "' has no actuator with role '" +
                                 role + "'");
      }
      return it->name;
    };
    if (transmission_info.joints.size() != 1 || transmission_info.actuators.size() != 2)
    {
      throw std::runtime_error("RelativeTransmission '" + transmission_info.name +
                               "' needs exactly one joint and two actuators");
    }
    return std::make_shared<RelativeTransmission>(transmission_info.joints.front().name, actuator_with_role("driven"),
                                                  actuator_with_role("reference"));
  }
};

}  // namespace mujoco_ros2_control_tests

PLUGINLIB_EXPORT_CLASS(mujoco_ros2_control_tests::RelativeTransmissionLoader, transmission_interface::TransmissionLoader)
