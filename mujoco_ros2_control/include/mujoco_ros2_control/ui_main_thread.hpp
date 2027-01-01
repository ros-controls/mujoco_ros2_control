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

#pragma once

#include <functional>
#include <future>

// macOS only: a GLFW window must live on the main thread of the process.
namespace mujoco_ros2_control::ui_main_thread
{
// Runs `spin` on a second thread, and posted UI tasks on the calling (main) thread until `spin` returns.
void run(std::function<void()> spin);

// Queues `task` for the main thread. The future is invalid if no run() can take it.
std::future<void> post(std::function<void()> task);

bool on_main_thread();
}  // namespace mujoco_ros2_control::ui_main_thread
