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

#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_helpers.hpp>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <memory>
#include <vector>

namespace mujoco_ros2_control
{

/**
 * @brief Applies the configured `cpu_affinity` and SCHED_FIFO priority to whichever thread calls this.
 *
 * Reads the `thread_priority` and `cpu_affinity` parameters from `node` and applies them. `cpu_affinity` may be a
 * single integer or an integer array parameter; if unset, no affinity is applied.
 *
 * @param node The node whose parameters (if any) are read, and whose logger is used.
 * @param default_thread_priority SCHED_FIFO priority used if `thread_priority` is unset.
 * @param thread_label Human-readable name of the calling thread, used in log messages.
 */
inline void apply_realtime_thread_settings(const rclcpp::Node::SharedPtr& node, int default_thread_priority,
                                           const char* thread_label)
{
  const int thread_priority = node->get_parameter_or<int>("thread_priority", default_thread_priority);

  rclcpp::Parameter cpu_affinity_param;
  if (node->get_parameter("cpu_affinity", cpu_affinity_param))
  {
    std::vector<int> cpus = {};
    if (cpu_affinity_param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
    {
      cpus = { static_cast<int>(cpu_affinity_param.as_int()) };
    }
    else if (cpu_affinity_param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
    {
      const auto cpu_affinity_param_array = cpu_affinity_param.as_integer_array();
      std::for_each(cpu_affinity_param_array.begin(), cpu_affinity_param_array.end(),
                    [&cpus](int cpu) { cpus.push_back(static_cast<int>(cpu)); });
    }
    const auto affinity_result = realtime_tools::set_current_thread_affinity(cpus);
    if (!affinity_result.first)
    {
      RCLCPP_WARN(node->get_logger(), "Unable to set the CPU affinity for the %s: '%s'", thread_label,
                  affinity_result.second.c_str());
    }
  }

  if (!realtime_tools::configure_sched_fifo(thread_priority))
  {
    RCLCPP_WARN(node->get_logger(),
                "Could not enable FIFO RT scheduling policy for the %s: error <%i>(%s). See "
                "[https://control.ros.org/master/doc/ros2_control/controller_manager/doc/userdoc.html] "
                "for details on how to enable realtime scheduling.",
                thread_label, errno, strerror(errno));
  }
  else
  {
    RCLCPP_INFO(node->get_logger(), "Successfully set up FIFO RT scheduling policy for the %s with priority %i.",
                thread_label, thread_priority);
  }
}

}  // namespace mujoco_ros2_control
