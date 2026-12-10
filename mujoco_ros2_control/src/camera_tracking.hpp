/**
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef MUJOCO_ROS2_CONTROL__CAMERA_TRACKING_HPP_
#define MUJOCO_ROS2_CONTROL__CAMERA_TRACKING_HPP_

#include <string>

#include <mujoco/mujoco.h>

namespace mujoco_ros2_control::detail
{

/**
 * @brief Make @p cam track the body named @p body_name.
 *
 * The body position in @p data must be up to date (e.g. after mj_forward). Returns false and leaves
 * @p cam unchanged if no such body exists or if it is the world body.
 */
inline bool track_body(const mjModel* model, const mjData* data, const std::string& body_name, mjvCamera& cam)
{
  const int body_id = mj_name2id(model, mjOBJ_BODY, body_name.c_str());
  if (body_id <= 0)
  {
    return false;
  }
  cam.type = mjCAMERA_TRACKING;
  cam.trackbodyid = body_id;
  cam.fixedcamid = -1;
  mju_copy3(cam.lookat, data->xpos + 3 * body_id);
  return true;
}

}  // namespace mujoco_ros2_control::detail

#endif  // MUJOCO_ROS2_CONTROL__CAMERA_TRACKING_HPP_
