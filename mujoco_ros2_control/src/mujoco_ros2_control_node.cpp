// Copyright 2020 ROS2-Control Development Team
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

#include <errno.h>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <hardware_interface/version.h>
#include <controller_manager/controller_manager.hpp>
#include <rclcpp/executors.hpp>
#include <realtime_tools/realtime_helpers.hpp>

using namespace std::chrono_literals;

namespace
{
// Reference: https://man7.org/linux/man-pages/man2/sched_setparam.2.html
// This value is used when configuring the main loop to use SCHED_FIFO scheduling
// We use a midpoint RT priority to allow maximum flexibility to users
int const kSchedPriority = 50;

// Applies the configured `cpu_affinity` and SCHED_FIFO priority to whichever thread calls this.
//
// This needs to run on more than just cm_thread (the read/update/write loop): when using sim time,
// cm_thread spends most of its time blocked inside cm->get_clock()->sleep_until(), which for a
// RCL_ROS_TIME clock only wakes once a /clock message has been received and processed - i.e. once
// whatever thread is spinning cm's executor runs that subscription's callback. SCHED_FIFO priority
// only helps a thread that is runnable and contending for CPU; it does nothing to speed up a thread
// that is asleep waiting on another, lower-priority thread to notify it. So cm_thread being
// SCHED_FIFO is not sufficient on its own - the executor thread needs the same treatment, or
// cm_thread's wakeups stay gated by whatever scheduling delay that thread experiences.
void apply_realtime_thread_settings(const std::shared_ptr<controller_manager::ControllerManager>& cm,
                                    int thread_priority, const char* thread_label)
{
  rclcpp::Parameter cpu_affinity_param;
  if (cm->get_parameter("cpu_affinity", cpu_affinity_param))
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
      RCLCPP_WARN(cm->get_logger(), "Unable to set the CPU affinity for the %s: '%s'", thread_label,
                  affinity_result.second.c_str());
    }
  }

  if (!realtime_tools::configure_sched_fifo(thread_priority))
  {
    RCLCPP_WARN(cm->get_logger(),
                "Could not enable FIFO RT scheduling policy for the %s: error <%i>(%s). See "
                "[https://control.ros.org/master/doc/ros2_control/controller_manager/doc/userdoc.html] "
                "for details on how to enable realtime scheduling.",
                thread_label, errno, strerror(errno));
  }
  else
  {
    RCLCPP_INFO(cm->get_logger(), "Successfully set up FIFO RT scheduling policy for the %s with priority %i.",
                thread_label, thread_priority);
  }
}

}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  std::shared_ptr<rclcpp::Executor> executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  std::string manager_node_name = "controller_manager";

  rclcpp::NodeOptions cm_node_options = controller_manager::get_cm_node_options();
  std::vector<std::string> node_arguments = cm_node_options.arguments();
  for (int i = 1; i < argc; ++i)
  {
    if (node_arguments.empty() && std::string(argv[i]) != "--ros-args")
    {
      // A simple way to reject non ros args
      continue;
    }
    node_arguments.push_back(argv[i]);
  }
  cm_node_options.arguments(node_arguments);

  auto cm = std::make_shared<controller_manager::ControllerManager>(executor, manager_node_name, "", cm_node_options);

  const bool use_sim_time = cm->get_parameter_or("use_sim_time", false);

  const bool has_realtime = realtime_tools::has_realtime_kernel();
  const bool lock_memory = cm->get_parameter_or<bool>("lock_memory", has_realtime);
  if (lock_memory)
  {
    const auto lock_result = realtime_tools::lock_memory();
    if (!lock_result.first)
    {
      RCLCPP_WARN(cm->get_logger(), "Unable to lock the memory: '%s'", lock_result.second.c_str());
    }
  }

  RCLCPP_INFO(cm->get_logger(), "update rate is %d Hz", cm->get_update_rate());
  const bool manage_overruns = cm->get_parameter_or<bool>("overruns.manage", true);
  RCLCPP_INFO(cm->get_logger(), "Overruns handling is : %s", manage_overruns ? "enabled" : "disabled");
  const int thread_priority = cm->get_parameter_or<int>("thread_priority", kSchedPriority);
  RCLCPP_INFO(cm->get_logger(), "Spawning %s RT thread with scheduler priority: %d", cm->get_name(), thread_priority);

  std::thread cm_thread([cm, thread_priority, use_sim_time, manage_overruns]() {
    // portable function that gets now from the cm on humble or later appropriately
    auto get_cm_now = [](const auto& ctrl_mgr) -> rclcpp::Time {
#if HARDWARE_INTERFACE_VERSION_MAJOR < 3
      return ctrl_mgr->now();
#else
      return ctrl_mgr->get_trigger_clock()->now();
#endif
    };

    apply_realtime_thread_settings(cm, thread_priority, "controller manager read/update/write thread");

    // CHANGED FROM UPSTREAM
    // We must wait for the clock to be running, which requires the simulation to have started so that the
    // physics loop will publish to the clock topic. To account for that, we must spin the executor
    // and the controller manager node to ensure the MuJoCo hardware interface is constructed and launched.
    // So instead, we just wait in the control loop so that the hardware interface can still start and run.
    //
    // TODO: Potentially remove this node depending on what comes out of the upstream PR:
    // https://github.com/ros-controls/ros2_control/pull/2654
    cm->get_clock()->wait_until_started();
    cm->get_clock()->sleep_for(rclcpp::Duration::from_seconds(1.0 / cm->get_update_rate()));

    // for calculating sleep time
    auto const period = std::chrono::nanoseconds(1'000'000'000 / cm->get_update_rate());

    // for calculating the measured period of the loop
    rclcpp::Time previous_time = get_cm_now(cm);
    std::this_thread::sleep_for(period);

    std::chrono::steady_clock::time_point next_iteration_time{ std::chrono::steady_clock::now() };
    // DIAGNOSTIC: wall-clock timestamp of the previous iteration, tracked independently of sim
    // time. Lets us tell apart two different failure modes that otherwise both look like "the
    // control loop saw a multi-cycle jump in sim state":
    //   (a) this thread itself woke up late (its own OS scheduling is the bottleneck), vs.
    //   (b) this thread woke up right on its ~nominal wall-clock cadence, but the sim clock it
    //       read had already jumped by more than one tick - which would point at delivery lag on
    //       whatever thread services the /clock subscription (the `executor->spin()` thread, a
    //       *different* thread from this one and not given any real-time priority), not at this
    //       loop's own scheduling.
    auto previous_wall_time = std::chrono::steady_clock::now();

    while (rclcpp::ok())
    {
      // calculate measured period
      auto const current_time = get_cm_now(cm);
      auto const measured_period = current_time - previous_time;
      previous_time = current_time;

      // DIAGNOSTIC: wall-clock period this iteration actually took, regardless of sim time.
      const auto current_wall_time = std::chrono::steady_clock::now();
      const auto wall_measured_period = current_wall_time - previous_wall_time;
      previous_wall_time = current_wall_time;

      // DIAGNOSTIC: the wall-clock overrun check below only runs when NOT using sim time, so it
      // never fires for this (use_sim_time == true) deployment. This is the sim-time equivalent,
      // augmented with the wall-clock period above so we can tell which of (a)/(b) above happened:
      // if measured_period (sim time) is well above the nominal period, more sim time (and
      // physics state change) has elapsed than one nominal cycle's worth; whether that's because
      // this thread woke up late, or woke up on time but read a clock that had already jumped,
      // is determined by whether wall_measured_period is *also* elevated.
      if (use_sim_time)
      {
        const double measured_period_ms = measured_period.seconds() * 1000.0;
        const double wall_measured_period_ms = std::chrono::duration<double, std::milli>(wall_measured_period).count();
        const double nominal_period_ms = std::chrono::duration<double, std::milli>(period).count();
        if (measured_period_ms > 1.5 * nominal_period_ms)
        {
          const bool wall_clock_also_late = wall_measured_period_ms > 1.5 * nominal_period_ms;
          RCLCPP_WARN(cm->get_logger(),
                      "Control loop cycle: sim-time period %.3f ms (~%.1fx nominal %.3f ms) while wall-clock "
                      "period was %.3f ms - %s",
                      measured_period_ms, measured_period_ms / nominal_period_ms, nominal_period_ms,
                      wall_measured_period_ms,
                      wall_clock_also_late ?
                          "this thread itself woke up late (its own scheduling is the bottleneck)." :
                          "this thread woke up on its normal wall-clock cadence; the sim clock it read had "
                          "already jumped ahead (check /clock subscription delivery on the executor thread, "
                          "not this loop's scheduling).");
        }
      }

      // execute update loop
      cm->read(get_cm_now(cm), measured_period);
      cm->update(get_cm_now(cm), measured_period);
      cm->write(get_cm_now(cm), measured_period);

      // wait until we hit the end of the period
      if (use_sim_time)
      {
        try
        {
          // `sleep_until` may throw if sim time stops (e.g., simulation shutdown).
          cm->get_clock()->sleep_until(current_time + period);
        }
        catch (const std::runtime_error& e)
        {
          RCLCPP_ERROR(cm->get_logger(), "Sleep_until failed with error: %s. Exiting control loop and aborting....",
                       e.what());
          break;
        }
      }
      else
      {
        next_iteration_time += period;
        const auto time_now = std::chrono::steady_clock::now();
        if (manage_overruns && next_iteration_time < time_now)
        {
          const double time_diff =
              static_cast<double>(
                  std::chrono::duration_cast<std::chrono::nanoseconds>(time_now - next_iteration_time).count()) /
              1.e6;
          const double cm_period = 1.e3 / static_cast<double>(cm->get_update_rate());
          const int overrun_count = static_cast<int>(std::ceil(time_diff / cm_period));
          RCLCPP_WARN_THROTTLE(cm->get_logger(), *cm->get_clock(), 1000,
                               "Overrun detected! The controller manager missed its desired rate of %d Hz. The loop "
                               "took %f ms (missed cycles : %d).",
                               cm->get_update_rate(), time_diff + cm_period, overrun_count + 1);
          next_iteration_time += (overrun_count * period);
        }
        std::this_thread::sleep_until(next_iteration_time);
      }
    }
  });

  // The executor thread (this one) services cm's /clock subscription, which is what cm_thread's
  // sim-time sleep_until() wakeup is actually gated on - see apply_realtime_thread_settings() above.
  // Without this, cm_thread can be fully SCHED_FIFO and still observe late wall-clock wakeups.
  // apply_realtime_thread_settings(cm, thread_priority, "executor thread (services /clock and other subscriptions)");

  executor->add_node(cm);
  executor->spin();
  cm_thread.join();
  rclcpp::shutdown();
  return 0;
}
