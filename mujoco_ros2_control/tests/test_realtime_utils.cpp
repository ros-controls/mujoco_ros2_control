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

#include <sched.h>

#include <rclcpp/rclcpp.hpp>

#include "mujoco_ros2_control/realtime_utils.hpp"

namespace
{

rclcpp::Node::SharedPtr make_node(const std::string& name, std::initializer_list<rclcpp::Parameter> overrides = {})
{
  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(true);
  options.automatically_declare_parameters_from_overrides(true);
  options.parameter_overrides(overrides);
  return std::make_shared<rclcpp::Node>(name, options);
}

// Fetches the calling thread's current CPU affinity mask, sorted.
std::vector<int> current_cpu_affinity()
{
  cpu_set_t mask;
  CPU_ZERO(&mask);
  EXPECT_EQ(sched_getaffinity(0, sizeof(mask), &mask), 0);
  std::vector<int> cpus;
  for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu)
  {
    if (CPU_ISSET(cpu, &mask))
    {
      cpus.push_back(cpu);
    }
  }
  return cpus;
}

// Stand-in for controller_manager::ControllerManager, which apply_realtime_thread_settings is
// also called with at its real call site (mujoco_ros2_control_node.cpp). Only its inheritance from
// rclcpp::Node matters here, not any ControllerManager-specific behavior.
class NodeSubclass : public rclcpp::Node
{
public:
  using rclcpp::Node::Node;
};

}  // namespace

class RealtimeUtilsTest : public ::testing::Test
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

  // apply_realtime_thread_settings mutates this thread's real CPU affinity, which would otherwise
  // leak between tests (unlike SCHED_FIFO priority, which every call fully overwrites).
  void SetUp() override
  {
    original_affinity_ = current_cpu_affinity();
  }

  void TearDown() override
  {
    cpu_set_t mask;
    CPU_ZERO(&mask);
    for (int cpu : original_affinity_)
    {
      CPU_SET(cpu, &mask);
    }
    sched_setaffinity(0, sizeof(mask), &mask);
  }

  std::vector<int> original_affinity_;
};

TEST_F(RealtimeUtilsTest, UsesDefaultPriorityWhenThreadPriorityUnset)
{
  auto node = make_node("rt_default_priority_test");
  EXPECT_NO_THROW(mujoco_ros2_control::apply_realtime_thread_settings(node, 37, "test thread"));

  if (sched_getscheduler(0) != SCHED_FIFO)
  {
    GTEST_SKIP() << "SCHED_FIFO not permitted in this environment (no CAP_SYS_NICE); skipping priority check.";
  }
  sched_param param{};
  ASSERT_EQ(sched_getparam(0, &param), 0);
  EXPECT_EQ(param.sched_priority, 37);
}

TEST_F(RealtimeUtilsTest, ExplicitThreadPriorityOverridesDefault)
{
  auto node = make_node("rt_explicit_priority_test", { rclcpp::Parameter("thread_priority", 21) });
  EXPECT_NO_THROW(mujoco_ros2_control::apply_realtime_thread_settings(node, 99, "test thread"));

  if (sched_getscheduler(0) != SCHED_FIFO)
  {
    GTEST_SKIP() << "SCHED_FIFO not permitted in this environment (no CAP_SYS_NICE); skipping priority check.";
  }
  sched_param param{};
  ASSERT_EQ(sched_getparam(0, &param), 0);
  EXPECT_EQ(param.sched_priority, 21);
}

TEST_F(RealtimeUtilsTest, SingleIntCpuAffinityIsApplied)
{
  auto node = make_node("rt_single_affinity_test", { rclcpp::Parameter("cpu_affinity", 0) });
  mujoco_ros2_control::apply_realtime_thread_settings(node, 10, "test thread");

  EXPECT_EQ(current_cpu_affinity(), std::vector<int>({ 0 }));
}

TEST_F(RealtimeUtilsTest, IntegerArrayCpuAffinityIsApplied)
{
  const int64_t available = realtime_tools::get_number_of_available_processors();
  ASSERT_GT(available, 0);
  // Use every available CPU so the test doesn't depend on a specific core existing.
  std::vector<int64_t> all_cpus;
  for (int64_t cpu = 0; cpu < available; ++cpu)
  {
    all_cpus.push_back(cpu);
  }

  auto node = make_node("rt_array_affinity_test", { rclcpp::Parameter("cpu_affinity", all_cpus) });
  mujoco_ros2_control::apply_realtime_thread_settings(node, 10, "test thread");

  const std::vector<int> expected(all_cpus.begin(), all_cpus.end());
  EXPECT_EQ(current_cpu_affinity(), expected);
}

TEST_F(RealtimeUtilsTest, UnsetCpuAffinityLeavesItUnchanged)
{
  const std::vector<int> before = current_cpu_affinity();
  auto node = make_node("rt_no_affinity_test");
  mujoco_ros2_control::apply_realtime_thread_settings(node, 10, "test thread");

  EXPECT_EQ(current_cpu_affinity(), before);
}

TEST_F(RealtimeUtilsTest, AcceptsNodeSubclassViaImplicitConversion)
{
  // Mirrors the real controller_manager call site: `cm` is a std::shared_ptr<ControllerManager>,
  // which converts implicitly to rclcpp::Node::SharedPtr because ControllerManager : public rclcpp::Node.
  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(true);
  options.automatically_declare_parameters_from_overrides(true);
  auto derived_node = std::make_shared<NodeSubclass>("rt_subclass_test", options);

  EXPECT_NO_THROW(mujoco_ros2_control::apply_realtime_thread_settings(derived_node, 10, "test thread"));
}

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
