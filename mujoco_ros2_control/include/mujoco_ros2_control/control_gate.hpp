/**
 * Copyright (c) 2026 PAL Robotics S.L.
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

#include <chrono>
#include <condition_variable>
#include <limits>
#include <mutex>

namespace mujoco_ros2_control
{

/**
 * @brief Largest difference in seconds between two sim times that are the same apart from rounding.
 *
 * The same time can be computed as a multiple of the timestep or as a sum of a time and a period, which round
 * differently. The value is far above these rounding errors and far below any usable timestep.
 */
constexpr double kSimTimeTolerance = 1e-7;

/**
 * @brief Keeps the physics from stepping past the control period covered by the latest command.
 *
 * A command computed from the state at sim time t covers the steps in [t, t + control period). The control loop opens the
 * gate up to the end of that period, and the physics loop waits at the end of it for the next command.
 * The gate stays open until the first command arrives, so the simulation runs freely without a control loop.
 */
class ControlGate
{
public:
  /**
   * @brief Sets the control period covered by each command. The gate never closes while it is zero (the default).
   */
  void set_control_period(double seconds)
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    control_period_ = seconds;
  }

  /**
   * @brief Opens the gate for the control period that starts at @p state_time.
   *
   * @param state_time Sim time of the state from which the latest command was computed.
   */
  void open_from(double state_time)
  {
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (control_period_ > 0.0)
      {
        open_until_ = state_time + control_period_;
      }
    }
    opened_.notify_all();
  }

  /**
   * @brief Opens the gate until the next call to open_from().
   */
  void release()
  {
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      open_until_ = std::numeric_limits<double>::infinity();
    }
    opened_.notify_all();
  }

  /**
   * @brief Whether the physics may step from @p sim_time.
   */
  bool is_open(double sim_time) const
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    return check_if_open(sim_time);
  }

  /**
   * @brief Blocks until the physics may step from @p sim_time.
   *
   * @return false if the gate is still closed after @p timeout.
   */
  bool wait_until_open(double sim_time, std::chrono::nanoseconds timeout) const
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return opened_.wait_for(lock, timeout, [&] { return check_if_open(sim_time); });
  }

private:
  bool check_if_open(double sim_time) const
  {
    return sim_time < open_until_ - kSimTimeTolerance;
  }

  mutable std::mutex mutex_;
  mutable std::condition_variable opened_;
  double control_period_{ 0.0 };
  double open_until_{ std::numeric_limits<double>::infinity() };
};

}  // namespace mujoco_ros2_control
