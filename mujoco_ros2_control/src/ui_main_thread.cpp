// Copyright (c) 2026, ros2_control Development Team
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

#include "mujoco_ros2_control/ui_main_thread.hpp"

#include <condition_variable>
#include <mutex>
#include <thread>
#include <utility>

namespace mujoco_ros2_control::ui_main_thread
{
namespace
{
std::mutex mutex;
std::condition_variable changed;
std::packaged_task<void()> pending;
std::thread::id main_id;
bool running = false;
}  // namespace

void run(std::function<void()> spin)
{
  std::unique_lock<std::mutex> lock(mutex);
  main_id = std::this_thread::get_id();
  running = true;
  std::thread spinner([&spin]() {
    spin();
    const std::lock_guard<std::mutex> guard(mutex);
    running = false;
    changed.notify_all();
  });
  while (true)
  {
    changed.wait(lock, []() { return pending.valid() || !running; });
    if (!pending.valid())
    {
      break;
    }
    auto task = std::move(pending);
    lock.unlock();
    task();
    lock.lock();
  }
  lock.unlock();
  spinner.join();
}

std::future<void> post(std::function<void()> task)
{
  const std::lock_guard<std::mutex> guard(mutex);
  // From the main thread itself, run() could never start the task while the caller waits for it.
  if (!running || pending.valid() || std::this_thread::get_id() == main_id)
  {
    return {};
  }
  pending = std::packaged_task<void()>(std::move(task));
  changed.notify_all();
  return pending.get_future();
}

bool on_main_thread()
{
  const std::lock_guard<std::mutex> guard(mutex);
  return std::this_thread::get_id() == main_id;
}
}  // namespace mujoco_ros2_control::ui_main_thread
