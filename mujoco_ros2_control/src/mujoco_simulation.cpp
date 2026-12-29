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

#include "mujoco_ros2_control/mujoco_simulation.hpp"
#include "array_safety.h"
#include "mujoco_ros2_control/sim_display_text.hpp"
#include "render_loop_exit.hpp"

#include <dlfcn.h>
#include <unistd.h>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <future>
#include <iostream>
#include <memory>
#include <new>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <std_msgs/msg/string.hpp>

#include <hardware_interface/version.h>
#include <rclcpp/version.h>
#include "ament_index_cpp/version.h"
#if AMENT_INDEX_CPP_VERSION_GTE(1, 13, 2)
#include <ament_index_cpp/get_package_share_path.hpp>
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#endif
#include <ament_index_cpp/get_resource.hpp>
#include <ament_index_cpp/get_resources.hpp>

#include <rclcpp/rclcpp.hpp>
#include "lodepng.h"

#define ROS_DISTRO_HUMBLE (HARDWARE_INTERFACE_VERSION_MAJOR < 3)

#define MUJOCO_PLUGIN_DIR "mujoco_plugin"

using namespace std::chrono_literals;

// constants
const double kSyncMisalign = 0.1;        // maximum misalignment before re-sync (simulation seconds)
const double kSimRefreshFraction = 0.7;  // fraction of refresh available for simulation
const int kErrorLength = 1024;           // load error string length

// How often /clock is repeated during that wait, in case the control loop missed the tick it is sleeping on
constexpr auto kClockRepeatPeriod = 1ms;

// The parts of the state on which the result of mj_step1() depends
constexpr int kStartedStepState = mjSTATE_FULLPHYSICS | mjSTATE_EQ_ACTIVE | mjSTATE_MOCAP_POS | mjSTATE_MOCAP_QUAT;

// Minimum wall time between two /clock messages while the control loop does not depend on them. Sending one takes about
// as long as a physics step, so a message per step would limit the speed of the simulation.
constexpr auto kClockMessagePeriod = 1ms;

using Seconds = std::chrono::duration<double>;

namespace mujoco_ros2_control
{
namespace mj = ::mujoco;
namespace mju = ::mujoco::sample_util;

/**
 * No-op UI adapter to support running the drivers in a headless environment.
 */
class HeadlessAdapter : public mj::PlatformUIAdapter
{
public:
  HeadlessAdapter() = default;
  ~HeadlessAdapter() override = default;

  std::pair<double, double> GetCursorPosition() const override
  {
    return { 0.0, 0.0 };
  }
  double GetDisplayPixelsPerInch() const override
  {
    return 96.0;
  }
  std::pair<int, int> GetFramebufferSize() const override
  {
    return { 800, 600 };
  }
  std::pair<int, int> GetWindowSize() const override
  {
    return { 800, 600 };
  }
  bool IsGPUAccelerated() const override
  {
    return false;
  }
  void PollEvents() override
  {
  }
  void SetClipboardString(const char* /*text*/) override
  {
  }
  void SetVSync(bool /*enabled*/) override
  {
  }
  void SetWindowTitle(const char* /*title*/) override
  {
  }
  bool ShouldCloseWindow() const override
  {
    return false;
  }
  void SwapBuffers() override
  {
  }
  void ToggleFullscreen() override
  {
  }

  bool IsLeftMouseButtonPressed() const override
  {
    return false;
  }
  bool IsMiddleMouseButtonPressed() const override
  {
    return false;
  }
  bool IsRightMouseButtonPressed() const override
  {
    return false;
  }

  bool IsAltKeyPressed() const override
  {
    return false;
  }
  bool IsCtrlKeyPressed() const override
  {
    return false;
  }
  bool IsShiftKeyPressed() const override
  {
    return false;
  }

  bool IsMouseButtonDownEvent(int /*act*/) const override
  {
    return false;
  }
  bool IsKeyDownEvent(int /*act*/) const override
  {
    return false;
  }

  int TranslateKeyCode(int /*key*/) const override
  {
    return 0;
  }
  mjtButton TranslateMouseButton(int /*button*/) const override
  {
    return mjBUTTON_NONE;
  }

  bool RefreshMjrContext(const mjModel* /*m*/, int /*fontscale*/) override
  {
    return false;
  }
};

/**
 * GlfwAdapter subclass that overrides right-arrow-key handling so that a single
 * simulation step is driven exclusively by the ROS control loop rather than by
 * MuJoCo's built-in viewer.
 *
 * When the simulation is paused, MuJoCo's default GlfwAdapter advances the
 * physics by one step (mj_step) on each right-arrow press or key-repeat event.
 * This class suppresses that native behaviour and instead sets step_requested_,
 * which the ROS control loop polls to advance the simulation.  This ensures
 * that ros2_controller read/update/write cycles are executed for every step and
 * that controller state remains consistent with the physics.
 *
 * All other keys are forwarded to the parent class unchanged so that the rest
 * of the MuJoCo viewer UI (play/pause, reset, rendering options, etc.) works
 * as normal.
 */
class ROS2ControlGlfwAdapter : public mj::GlfwAdapter
{
public:
  explicit ROS2ControlGlfwAdapter(std::atomic<bool>& step_requested) : step_requested_(step_requested)
  {
  }

protected:
  void OnKey(int key, int scancode, int act) override
  {
    // Intercept the right arrow key so only the ROS loop advances the physics,
    // preventing double-stepping (MuJoCo's native handler would also call mj_step).
    if (key == GLFW_KEY_RIGHT)
    {
      if (act == GLFW_PRESS || act == GLFW_REPEAT)
      {
        step_requested_.store(true);
      }
      return;
    }

    // Forward all other keys so normal UI behaviour is preserved.
    mj::GlfwAdapter::OnKey(key, scancode, act);
  }

private:
  std::atomic<bool>& step_requested_;
};

static rclcpp::Logger pluginLogger()
{
  return rclcpp::get_logger("mujoco_ros2_control.plugin_loader");
}

// Load all .so plugins from a directory, following symlinks, this is different from the upstream
static void loadPluginsFromDirectory(const std::string& plugin_dir)
{
  std::error_code ec;
  if (!std::filesystem::is_directory(plugin_dir, ec))
  {
    return;
  }

  // Prevent loading of duplicate libraries (with the same filename), remembering where each one came from.
  // Static because MuJoCo's plugin registry is process-global: a library loaded once stays loaded for every
  // simulation in this process, so the bookkeeping must outlive a single scan.
  static std::unordered_map<std::string, std::string> loaded_libraries;

  for (const auto& entry : std::filesystem::directory_iterator(plugin_dir, ec))
  {
    if (!entry.is_regular_file(ec))
    {
      continue;
    }

    const auto& path = entry.path();
    if (path.extension() != ".so")
    {
      continue;
    }
    const auto [loaded_it, inserted] = loaded_libraries.emplace(path.filename().string(), path.string());
    if (!inserted)
    {
      // Same filename from a different directory is likely a shadowed plugin, so make that visible.
      if (loaded_it->second != path.string())
      {
        RCLCPP_WARN(pluginLogger(),
                    "Skipping library '%s' because a library with the same filename was already loaded from '%s'",
                    path.c_str(), loaded_it->second.c_str());
      }
      else
      {
        RCLCPP_INFO(pluginLogger(), "Skipping already loaded library: '%s' in the directory: '%s'",
                    path.filename().c_str(), path.parent_path().c_str());
      }
      continue;
    }

    int before = mjp_pluginCount();
    mj_loadPluginLibrary(path.c_str());
    int after = mjp_pluginCount();
    if (after > before)
    {
      RCLCPP_INFO(pluginLogger(), "Plugins registered by library '%s':", path.filename().c_str());
      for (int i = before; i < after; ++i)
      {
        RCLCPP_INFO(pluginLogger(), "    %s", mjp_getPluginAtSlot(i)->name);
      }
    }
    else
    {
      RCLCPP_INFO(pluginLogger(), "No plugins loaded from: '%s'", path.c_str());
    }
  }
}

// Looks up the installed mujoco simulate application's directory to include upstream mujoco plugins.
static std::vector<std::string> mujocoLibraryPluginDirs()
{
  Dl_info info;
  if (dladdr(reinterpret_cast<void*>(&mj_loadPluginLibrary), &info) == 0 || info.dli_fname == nullptr)
  {
    return {};
  }

  // Resolves symlinks and relative paths so that the parent path is the actual location of library
  std::error_code ec;
  const std::filesystem::path lib_path = std::filesystem::weakly_canonical(info.dli_fname, ec);
  const std::filesystem::path lib_dir = (ec ? std::filesystem::path(info.dli_fname) : lib_path).parent_path();
  RCLCPP_INFO(pluginLogger(), "Looking for stock MuJoCo plugins relative to: %s", lib_dir.c_str());
  return { (lib_dir / MUJOCO_PLUGIN_DIR).string(), (lib_dir / ".." / "bin" / MUJOCO_PLUGIN_DIR).string() };
}

// scan for libraries in the plugin directory to load additional plugins
static void scanPluginLibraries()
{
  // check and print plugins that are linked directly into the executable
  int nplugin = mjp_pluginCount();
  if (nplugin)
  {
    RCLCPP_INFO(pluginLogger(), "Built-in plugins:");
    for (int i = 0; i < nplugin; ++i)
    {
      RCLCPP_INFO(pluginLogger(), "    %s", mjp_getPluginAtSlot(i)->name);
    }
  }

  // Scan directories explicitly requested through MUJOCO_PLUGIN_PATH
  if (const char* plugin_path = std::getenv("MUJOCO_PLUGIN_PATH"))
  {
    std::stringstream paths(plugin_path);
    std::string plugin_dir;
    while (std::getline(paths, plugin_dir, ':'))
    {
      if (!plugin_dir.empty())
      {
        RCLCPP_INFO(pluginLogger(), "Loading MuJoCo plugins from MUJOCO_PLUGIN_PATH entry: %s", plugin_dir.c_str());
        loadPluginsFromDirectory(plugin_dir);
      }
    }
  }

  // Then try to find all packages that registered mujoco plugins via the ament resource index
  // get_resources/get_resource were deprecated in https://github.com/ament/ament_index/pull/120
#if AMENT_INDEX_CPP_VERSION_GTE(1, 13, 2)
  auto plugins = ament_index_cpp::get_resources_by_name("mujoco_plugins");
  for (const auto& [package_name, _] : plugins)
  {
    auto resource = ament_index_cpp::get_resource("mujoco_plugins", package_name);
    if (resource.resourcePath.has_value())
    {
      const std::string plugin_dir = (resource.resourcePath.value() / resource.contents).string();
#else
  auto plugins = ament_index_cpp::get_resources("mujoco_plugins");
  for (const auto& [package_name, _] : plugins)
  {
    std::string content;
    std::string prefix;
    if (ament_index_cpp::get_resource("mujoco_plugins", package_name, content, &prefix))
    {
      const std::string plugin_dir = prefix + "/" + content;
#endif
      RCLCPP_INFO(pluginLogger(), "Loading MuJoCo plugins from package '%s': %s", package_name.c_str(),
                  plugin_dir.c_str());
      loadPluginsFromDirectory(plugin_dir);
    }
  }

  // Lastly, include mujoco stock plugins
  for (const auto& plugin_dir : mujocoLibraryPluginDirs())
  {
    loadPluginsFromDirectory(plugin_dir);
  }
}

//------------------------------------------- simulation
//-------------------------------------------

static const char* Diverged(int disableflags, const mjData* d)
{
  if (disableflags & mjDSBL_AUTORESET)
  {
    for (mjtWarning w : { mjWARN_BADQACC, mjWARN_BADQVEL, mjWARN_BADQPOS })
    {
      if (d->warning[w].number > 0)
      {
        return mju_warningText(w, d->warning[w].lastinfo);
      }
    }
  }
  return nullptr;
}

static mjModel* loadModelFromFile(const char* file, mj::Simulate& sim)
{
  mjModel* mnew = 0;

  // this copy is needed so that the mju::strlen call below compiles
  char filename[mj::Simulate::kMaxFilenameLength];
  mju::strcpy_arr(filename, file);

  // load and compile
  char loadError[kErrorLength] = "";
  auto load_start = mj::Simulate::Clock::now();
  if (mju::strlen_arr(filename) > 4 && !std::strncmp(filename + mju::strlen_arr(filename) - 4, ".mjb",
                                                     mju::sizeof_arr(filename) - mju::strlen_arr(filename) + 4))
  {
    mnew = mj_loadModel(filename, nullptr);
    if (!mnew)
    {
      mju::strcpy_arr(loadError, "could not load binary model");
    }
  }
  else
  {
    mnew = mj_loadXML(filename, nullptr, loadError, kErrorLength);

    // remove trailing newline character from loadError
    if (loadError[0])
    {
      auto error_length = mju::strlen_arr(loadError);
      if (loadError[error_length - 1] == '\n')
      {
        loadError[error_length - 1] = '\0';
      }
    }
  }
  auto load_interval = mj::Simulate::Clock::now() - load_start;
  double load_seconds = Seconds(load_interval).count();

  if (!mnew)
  {
    std::printf("%s\n", loadError);
    mju::strcpy_arr(sim.load_error, loadError);
    return nullptr;
  }

  // compiler warning: print and pause
  if (loadError[0])
  {
    // mj_forward() below will print the warning message
    std::printf("Model compiled, but simulation warning (paused):\n  %s\n", loadError);
    sim.run = 0;
  }

  // if no error and load took more than 1/4 seconds, report load time
  else if (load_seconds > 0.25)
  {
    mju::sprintf_arr(loadError, "Model loaded in %.2g seconds", load_seconds);
  }

  mju::strcpy_arr(sim.load_error, loadError);
  return mnew;
}

static mjModel* loadModelFromTopic(rclcpp::Node::SharedPtr node, const std::string& topic_name)
{
  mjModel* mnew = 0;
  std::string robot_description;

  rclcpp::QoS qos_profile(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
  qos_profile.reliable().transient_local().keep_last(1);
  RCLCPP_INFO(node->get_logger(), "Trying to get the MuJoCo model from topic '%s'", topic_name.c_str());

  // Try to get mujoco_model via topic
  auto mujoco_model_sub = node->create_subscription<std_msgs::msg::String>(
      topic_name, qos_profile, [&](const std_msgs::msg::String::ConstSharedPtr msg) {
        if (!msg->data.empty() && robot_description.empty())
          robot_description = msg->data;
      });

  auto start = std::chrono::steady_clock::now();
  auto timeout = std::chrono::seconds(120);

  while (robot_description.empty() && rclcpp::ok())
  {
    auto now = std::chrono::steady_clock::now();

    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000, "Waiting for '%s'...", topic_name.c_str());

    if (now - start > timeout)
    {
      RCLCPP_WARN(node->get_logger(), "Timeout waiting for '%s' topic.", topic_name.c_str());
      return nullptr;
    }

    rclcpp::sleep_for(std::chrono::milliseconds(200));
  }

  if (!robot_description.empty())
  {
    // Load MuJoCo model
    char error[1000] = "Could not load XML model";

    mjSpec* spec = nullptr;
    spec = mj_parseXMLString(robot_description.c_str(), nullptr, error, 1000);
    if (!spec)
    {
      RCLCPP_FATAL(node->get_logger(), "Failed to parse spec from XML topic string: %s", error);
      mj_deleteSpec(spec);
      return nullptr;
    }

    mnew = mj_compile(spec, nullptr);
    if (!mnew)
    {
      const char* myerr = mjs_getError(spec);
      RCLCPP_INFO(node->get_logger(), "Error %s", myerr);
      RCLCPP_FATAL(node->get_logger(), "Failed to compile MuJoCo model: %s", error);
      mj_deleteSpec(spec);
      return nullptr;
    }
    mj_deleteSpec(spec);
    RCLCPP_INFO(node->get_logger(), "Model body count: %ld", static_cast<long>(mnew->nbody));
    RCLCPP_INFO(node->get_logger(), "Model geom count: %ld", static_cast<long>(mnew->ngeom));
  }
  return mnew;
}

static mjModel* LoadModel(const char* file, const std::string& topic, mj::Simulate& sim, rclcpp::Node::SharedPtr node)
{
  // Try to get the MuJoCo model from URDF.
  // If it is not available, create a subscription and listen for the model on a topic.

  // this copy is needed so that the mju::strlen call below compiles
  char filename[mj::Simulate::kMaxFilenameLength];
  mju::strcpy_arr(filename, file);

  // load model from path if the filename is not empty
  if (filename[0])
  {
    return loadModelFromFile(file, sim);
  }
  // Try to get the MuJoCo model from topic
  return loadModelFromTopic(node, topic);
}

MujocoSimulation::~MujocoSimulation()
{
  shutdown();

  // Cleanup data and the model, if they haven't been
  if (mj_data_)
  {
    mj_deleteData(mj_data_);
  }
  for (mjData* snapshot : { snapshot_write_, snapshot_read_ })
  {
    if (snapshot)
    {
      mj_deleteData(snapshot);
    }
  }
  if (mj_model_)
  {
    mj_deleteModel(mj_model_);
  }
}

bool MujocoSimulation::initialize(rclcpp::Node::SharedPtr node, const std::string& model_path,
                                  const std::string& mujoco_model_topic, double sim_speed_factor, bool headless,
                                  const std::string& camera_tracked_body)
{
  explicit_shutdown_requested_.store(false);
  node_ = node;
  model_path_ = model_path;
  mujoco_model_topic_ = mujoco_model_topic;
  sim_speed_factor_ = sim_speed_factor;
  headless_ = headless;
  camera_tracked_body_ = camera_tracked_body;

  if (sim_speed_factor_ > 0)
  {
    RCLCPP_INFO(get_logger(), "Running the simulation at %.2f percent speed", sim_speed_factor_ * 100.0);
  }
  else
  {
    RCLCPP_INFO(get_logger(), "No sim_speed set, using the setting from the UI");
  }

  RCLCPP_INFO_EXPRESSION(get_logger(), headless_, "Running in HEADLESS mode.");

  // We essentially reconstruct the 'simulate.cc::main()' function here, and
  // launch a Simulate object with all necessary rendering process/options
  // attached.

  // scan for libraries in the plugin directory to load additional plugins
  RCLCPP_INFO(get_logger(), "Scanning plugin libraries...");
  scanPluginLibraries();

  // Retain scope
  mjv_defaultCamera(&cam_);
  mjv_defaultOption(&opt_);
  mjv_defaultPerturb(&pert_);

  // There is a timing issue here as the rendering context must be attached to
  // the executing thread, but we require the simulation to be available on
  // init. So we spawn the sim in the rendering thread prior to proceeding with
  // initialization.
  RCLCPP_INFO(get_logger(), "Initializing simulation...");
  auto sim_ready = std::make_shared<std::promise<void>>();
  std::future<void> sim_ready_future = sim_ready->get_future();

  if (headless_)
  {
    sim_ = std::make_unique<mj::Simulate>(std::make_unique<HeadlessAdapter>(), &cam_, &opt_, &pert_,
                                          /* is_passive = */ false);

    // Notify sim that we are ready
    sim_ready->set_value();
  }
  else
  {
    // Launch the UI loop in the background
    ui_thread_ = std::thread([this, sim_ready]() {
      sim_ = std::make_unique<mj::Simulate>(std::make_unique<ROS2ControlGlfwAdapter>(keyboard_step_requested_), &cam_,
                                            &opt_, &pert_,
                                            /* is_passive = */ false);

      // Add ros2 control icon for the taskbar
#if AMENT_INDEX_CPP_VERSION_GTE(1, 13, 2)
      std::string icon_location =
          (ament_index_cpp::get_package_share_path("mujoco_ros2_control") / "resources/mujoco_logo.png").string();
#else
      std::string icon_location =
          ament_index_cpp::get_package_share_directory("mujoco_ros2_control") + "/resources/mujoco_logo.png";
#endif
      std::vector<unsigned char> image;
      unsigned width, height;
      unsigned error = lodepng::decode(image, width, height, icon_location);

      // Only process the icon if we successfully loaded it. Otherwise, just proceed without
      if (error)
      {
        RCLCPP_WARN(get_logger(), "LodePNG error %u: %s. Icon file not loaded: %s", error, lodepng_error_text(error),
                    icon_location.c_str());
      }
      else
      {
        GLFWimage icon;
        icon.width = width;
        icon.height = height;
        icon.pixels = image.data();
        glfwSetWindowIcon(glfwGetCurrentContext(), 1, &icon);
      }

      // Set glfw window size to max size of the primary monitor
      const GLFWvidmode* mode = glfwGetVideoMode(glfwGetPrimaryMonitor());
      glfwSetWindowSize(glfwGetCurrentContext(), mode->width, mode->height);

      // Hide UI panels programmatically
      sim_->ui0_enable = false;  // Hide left panel
      sim_->ui1_enable = false;  // Hide right panel

      // Notify sim that we are ready
      sim_ready->set_value();

      // Blocks until terminated
      RCLCPP_INFO(get_logger(), "Starting the MuJoCo rendering thread...");
      sim_->RenderLoop();

      if (detail::handle_render_loop_exit(sim_->exitrequest, explicit_shutdown_requested_,
                                          node_->get_node_base_interface()->get_context()))
      {
        RCLCPP_INFO(get_logger(), "MuJoCo rendering window closed; shut down its ROS context.");
      }
    });
  }

  if (sim_ready_future.wait_for(10s) == std::future_status::timeout)
  {
    RCLCPP_FATAL(get_logger(), "Timed out waiting to start simulation rendering!");
    return false;
  }
  RCLCPP_INFO(get_logger(), "Sim ready, continuing initialization...");

  // We maintain a pointer to the mutex so that we can lock from here, too.
  // Is this a terrible idea? Maybe, but it lets us use their libraries as is...
  sim_mutex_ = &sim_->mtx;

  // Load the model and data prior to hw registration and starting the physics thread
  sim_->LoadMessage(model_path_.c_str());

  // Time publisher will be pushed from the physics_thread_
  RCLCPP_INFO(get_logger(), "Constructing clock publisher.");
  clock_publisher_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 1);
  clock_realtime_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<rosgraph_msgs::msg::Clock>>(clock_publisher_);

  // Initialize services
  // For humble compatibility.
#if RCLCPP_VERSION_MAJOR >= 17
  rclcpp::QoS qos_services =
      rclcpp::QoS(rclcpp::QoSInitialization(RMW_QOS_POLICY_HISTORY_KEEP_ALL, 1)).reliable().durability_volatile();
#else
  const rmw_qos_profile_t qos_services = { RMW_QOS_POLICY_HISTORY_KEEP_ALL,
                                           1,  // message queue depth
                                           RMW_QOS_POLICY_RELIABILITY_RELIABLE,
                                           RMW_QOS_POLICY_DURABILITY_VOLATILE,
                                           RMW_QOS_DEADLINE_DEFAULT,
                                           RMW_QOS_LIFESPAN_DEFAULT,
                                           RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
                                           RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
                                           false };
#endif
  reset_world_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  set_pause_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  step_simulation_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  set_free_joint_state_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  reset_world_service_ = node_->create_service<mujoco_ros2_control_msgs::srv::ResetWorld>(
      "~/reset_world",
      std::bind(&MujocoSimulation::reset_world_callback, this, std::placeholders::_1, std::placeholders::_2),
      qos_services, reset_world_cb_group_);
  RCLCPP_INFO(get_logger(), "Created reset_world service at: %s/reset_world", node_->get_fully_qualified_name());

  set_pause_service_ = node_->create_service<mujoco_ros2_control_msgs::srv::SetPause>(
      "~/set_pause",
      std::bind(&MujocoSimulation::set_pause_callback, this, std::placeholders::_1, std::placeholders::_2),
      qos_services, set_pause_cb_group_);
  RCLCPP_INFO(get_logger(), "Created set_pause service at: %s/set_pause", node_->get_fully_qualified_name());

  step_simulation_service_ = node_->create_service<mujoco_ros2_control_msgs::srv::StepSimulation>(
      "~/step_simulation",
      std::bind(&MujocoSimulation::step_simulation_callback, this, std::placeholders::_1, std::placeholders::_2),
      qos_services, step_simulation_cb_group_);
  RCLCPP_INFO(get_logger(), "Created step_simulation service at: %s/step_simulation", node_->get_fully_qualified_name());

  set_free_joint_state_service_ = node_->create_service<mujoco_ros2_control_msgs::srv::SetFreeJointState>(
      "~/set_free_joint_state",
      std::bind(&MujocoSimulation::set_free_joint_state_callback, this, std::placeholders::_1, std::placeholders::_2),
      qos_services, set_free_joint_state_cb_group_);
  RCLCPP_INFO(get_logger(), "Created set_free_joint_state service at: %s/set_free_joint_state",
              node_->get_fully_qualified_name());

  // Finish initialization by loading the model and initializing the model and control data containers.
  RCLCPP_INFO(get_logger(), "Loading model...");
  mj_model_ = LoadModel(model_path_.c_str(), mujoco_model_topic_, *sim_, node_);
  if (!mj_model_)
  {
    RCLCPP_FATAL(get_logger(), "MuJoCo failed to load the model");
    return false;
  }

  {
    std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);
    mj_data_ = mj_makeData(mj_model_);
    snapshot_write_ = mj_makeData(mj_model_);
    snapshot_read_ = mj_makeData(mj_model_);
    snapshot_ready_ = false;

    // Initialize containers for data sharing
    ctrl_staged_.assign(mj_model_->nu, 0.0);
    qfrc_applied_staged_.assign(mj_model_->nv, 0.0);
    control_inputs_staged_ = false;

    if (mj_data_ && snapshot_write_ && snapshot_read_)
    {
      // Seed both snapshot buffers so a consumer that arrives before the first physics-loop
      // refresh still sees valid initial data.
      mj_copyData(snapshot_read_, mj_model_, mj_data_);
      refresh_data_snapshot();
      publish_control_state();
    }

    // if there is an id set in the global settings, use that as the initial fixed camera
    if (mj_model_->vis.global.cameraid >= 0 && mj_model_->vis.global.cameraid < mj_model_->ncam)
    {
      sim_->cam.fixedcamid = mj_model_->vis.global.cameraid;
      sim_->cam.type = mjCAMERA_FIXED;
    }

    // otherwise use default free camera
    else
    {
      mjv_defaultFreeCamera(mj_model_, &sim_->cam);
    }
  }
  if (!mj_data_ || !snapshot_write_ || !snapshot_read_)
  {
    RCLCPP_FATAL(get_logger(), "Could not allocate mjData for '%s'", model_path_.c_str());
    return false;
  }

  return true;
}

bool MujocoSimulation::apply_keyframe(const std::string& keyframe_name)
{
  int keyframe_id = mj_name2id(mj_model_, mjOBJ_KEY, keyframe_name.c_str());
  if (keyframe_id == -1)
  {
    RCLCPP_ERROR(get_logger(), "Failed to find keyframe : '%s' in the MuJoCo model!", keyframe_name.c_str());
    return false;
  }

  const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);

  const auto prev_sim_time = mj_data_->time;
  mj_resetDataKeyframe(mj_model_, mj_data_, keyframe_id);
  mj_data_->time = prev_sim_time;

  return true;
}

void MujocoSimulation::apply_tracking_camera()
{
  if (camera_tracked_body_.empty())
  {
    return;
  }

  const int body_id = mj_name2id(mj_model_, mjOBJ_BODY, camera_tracked_body_.c_str());
  if (body_id == -1)
  {
    RCLCPP_WARN(get_logger(),
                "Body '%s' requested for camera tracking was not found in the MuJoCo model. "
                "Falling back to the free camera.",
                camera_tracked_body_.c_str());
    return;
  }

  const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);
  cam_.type = mjCAMERA_TRACKING;
  cam_.trackbodyid = body_id;
  cam_.fixedcamid = -1;

  RCLCPP_INFO(get_logger(), "Viewer camera is tracking body '%s' (id %d).", camera_tracked_body_.c_str(), body_id);
}

void MujocoSimulation::capture_initial_state()
{
  const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);
  initial_qpos_.assign(mj_data_->qpos, mj_data_->qpos + mj_model_->nq);
  initial_qvel_.assign(mj_data_->qvel, mj_data_->qvel + mj_model_->nv);
  initial_ctrl_.assign(mj_data_->ctrl, mj_data_->ctrl + mj_model_->nu);
}

void MujocoSimulation::set_reset_callback(ResetCallback callback)
{
  reset_callback_ = std::move(callback);
}

void MujocoSimulation::set_pre_step_callback(PreStepCallback callback)
{
  // Don't drop in a nullptr if requested, just pass an empty function.
  PreStepCallback next = callback ? std::move(callback) : PreStepCallback([](mjData* /*data*/) {});

  // Plugins may be registered after the physics thread is already running, so the loop
  // could otherwise be reading pre_step_callback_ while we assign to it.
  const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);
  pre_step_callback_ = std::move(next);
}

void MujocoSimulation::start_physics_thread()
{
  // Disable the rangefinder flag at startup so that we don't get the yellow lines.
  // We can still turn this on manually if desired.
  sim_->opt.flags[mjVIS_RANGEFINDER] = false;
  // Turn off site rendering so that the visualization is more realistic.
  // These can still be turned on in the visualizer.
  for (int i = 0; i < mjNGROUP; i++)
  {
    sim_->opt.sitegroup[i] = 0;
  }

  // When the interface is activated, we start the physics engine.
  physics_thread_ = std::thread([this]() {
    // Load the simulation and do an initial forward pass
    RCLCPP_INFO(get_logger(), "Starting the MuJoCo physics thread...");
    if (this->headless_)
    {
      const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);
      sim_->m_ = mj_model_;
      sim_->d_ = mj_data_;
      mju::strcpy_arr(sim_->filename, model_path_.c_str());
    }
    else
    {
      sim_->Load(mj_model_, mj_data_, model_path_.c_str());
    }

    // Must follow the load: Simulate resets to the free camera whenever it loads a new model.
    this->apply_tracking_camera();

    // lock the sim mutex
    {
      const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);
      mj_forward(mj_model_, mj_data_);
    }
    // Blocks until terminated
    physics_loop();
  });
}

void MujocoSimulation::shutdown()
{
  explicit_shutdown_requested_.store(true);

  // If sim_ is created and running, clean shut it down
  if (sim_)
  {
    sim_->exitrequest.store(true);
    sim_->run = false;

    // Unblock any pending step_simulation call so its executor thread is not held until timeout.
    abort_pending_steps(false);

    if (physics_thread_.joinable())
    {
      physics_thread_.join();
    }
    if (ui_thread_.joinable())
    {
      ui_thread_.join();
    }
  }
}

void MujocoSimulation::reset_world_state(bool fill_initial_state)
{
  reset_world_state(fill_initial_state, mujoco_ros2_control_msgs::msg::SimulationState{});
}

void MujocoSimulation::reset_world_state(bool fill_initial_state,
                                         const mujoco_ros2_control_msgs::msg::SimulationState& state_overrides)
{
  /// @note This method assumes sim_mutex_ is already held by the caller

  // Save the simulation time to preserve ROS clock continuity
  const mjtNum saved_time = mj_data_->time;

  if (fill_initial_state)
  {
    // Reset all positions, velocities and controls to initial state
    std::copy(initial_qpos_.begin(), initial_qpos_.end(), mj_data_->qpos);
    std::copy(initial_qvel_.begin(), initial_qvel_.end(), mj_data_->qvel);
    std::copy(initial_ctrl_.begin(), initial_ctrl_.end(), mj_data_->ctrl);
  }

  // Reset actuator activations (for muscles and similar)
  std::fill(mj_data_->act, mj_data_->act + mj_model_->na, 0.0);

  // Reset warmstart accelerations
  std::fill(mj_data_->qacc_warmstart, mj_data_->qacc_warmstart + mj_model_->nv, 0.0);

  // Reset sensor data
  std::fill(mj_data_->sensordata, mj_data_->sensordata + mj_model_->nsensordata, 0.0);

  // Reset actuator forces
  std::fill(mj_data_->actuator_force, mj_data_->actuator_force + mj_model_->nu, 0.0);

  // Reset applied forces
  std::fill(mj_data_->qfrc_applied, mj_data_->qfrc_applied + mj_model_->nv, 0.0);
  std::fill(mj_data_->xfrc_applied, mj_data_->xfrc_applied + 6 * mj_model_->nbody, 0.0);

  // Restore equality-constraint activations to their MJCF defaults
  std::copy(mj_model_->eq_active0, mj_model_->eq_active0 + mj_model_->neq, mj_data_->eq_active);

  {
    // Clear staged control inputs so stale commands from before the reset are not re-applied
    // on the next step.
    const std::lock_guard<std::mutex> staging_lock(control_staging_mutex_);
    control_inputs_staged_ = false;
    std::fill(ctrl_staged_.begin(), ctrl_staged_.end(), 0.0);
    std::fill(qfrc_applied_staged_.begin(), qfrc_applied_staged_.end(), 0.0);
  }

  // Restore simulation time to preserve ROS clock continuity
  mj_data_->time = saved_time;

  // Apply single-DOF joint overrides on top of the restored state.
  apply_joint_state_overrides(state_overrides.joint_states);

  // Apply free-joint overrides. Their frame_ids resolve against post-reset body poses
  // (including the single-DOF overrides above), so refresh kinematics before applying.
  if (!state_overrides.free_joints.empty())
  {
    mj_kinematics(mj_model_, mj_data_);
    apply_free_joint_states(state_overrides.free_joints);
  }

  // Run forward dynamics to update derived quantities
  mj_forward(mj_model_, mj_data_);

  // Make the reset state visible to snapshot readers before HW-side bookkeeping runs
  refresh_data_snapshot();
  publish_control_state();

  // Delegate HW-side bookkeeping (PID resets, command/state interface sync, etc.)
  if (reset_callback_)
  {
    reset_callback_(fill_initial_state);
  }
}

void MujocoSimulation::reset_world_callback(
    const std::shared_ptr<mujoco_ros2_control_msgs::srv::ResetWorld::Request> request,
    std::shared_ptr<mujoco_ros2_control_msgs::srv::ResetWorld::Response> response)
{
  RCLCPP_INFO_EXPRESSION(get_logger(), !request->keyframe.empty(), "Reset world service called with keyframe: '%s'",
                         request->keyframe.c_str());
  RCLCPP_INFO_EXPRESSION(get_logger(), request->keyframe.empty(),
                         "Reset world service called. Resetting to initial keyframe...");
  const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);

  // Validate every override before touching any state, so an invalid entry leaves the world
  // un-reset. Validation only checks names and shapes against the model; free-joint frame_ids
  // resolve against post-reset body poses when reset_world_state applies the overrides.
  std::string error_message;
  if (!validate_joint_state_overrides(request->state_overrides.joint_states, error_message) ||
      !validate_free_joint_states(request->state_overrides.free_joints, error_message))
  {
    response->message = error_message + " Not resetting world.";
    RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
    response->success = false;
    return;
  }

  bool fill_initial_state = request->keyframe.empty();
  if (!fill_initial_state)
  {
    if (!apply_keyframe(request->keyframe))
    {
      response->message = "Failed to apply keyframe: '" + request->keyframe + "'. Not resetting world.";
      RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
      response->success = false;
      return;
    }
  }

  reset_world_state(fill_initial_state, request->state_overrides);
  response->success = true;
  const std::string keyframe_str = fill_initial_state ? "initial" : ("'" + request->keyframe + "'");
  response->message = "Successfully reset the MuJoCo world to the " + keyframe_str + " state.";
  // Reported separately: the two fields are keyed differently (joint name vs. body name).
  const size_t num_joint_overrides = request->state_overrides.joint_states.name.size();
  const size_t num_free_joint_overrides = request->state_overrides.free_joints.size();
  if (num_joint_overrides > 0 || num_free_joint_overrides > 0)
  {
    response->message += " Applied " + std::to_string(num_joint_overrides) + " joint and " +
                         std::to_string(num_free_joint_overrides) + " free-joint override(s).";
  }

  RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
}

void MujocoSimulation::set_pause_callback(const std::shared_ptr<mujoco_ros2_control_msgs::srv::SetPause::Request> request,
                                          std::shared_ptr<mujoco_ros2_control_msgs::srv::SetPause::Response> response)
{
  const bool currently_paused = !sim_->run;
  if (currently_paused == request->paused)
  {
    response->success = true;
    response->message = std::string("Simulation is already ") + (request->paused ? "paused." : "running.");
    RCLCPP_DEBUG(get_logger(), "%s", response->message.c_str());
    return;
  }

  sim_->run = !request->paused;

  if (!request->paused)
  {
    // Force timing re-sync so the physics loop doesn't try to catch up on
    // accumulated wall-clock time that elapsed while paused.
    sim_->speed_changed = true;

    // If step_simulation is currently blocking with pending steps, abort those steps
    // immediately rather than waiting for the physics loop to detect the transition.
    // This ensures step_simulation_callback unblocks and frees its executor thread
    // without any additional latency.
    abort_pending_steps(false);
  }

  response->success = true;
  response->message = std::string("Simulation ") + (request->paused ? "paused." : "resumed.");
  RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
}

void MujocoSimulation::step_simulation_callback(
    const std::shared_ptr<mujoco_ros2_control_msgs::srv::StepSimulation::Request> request,
    std::shared_ptr<mujoco_ros2_control_msgs::srv::StepSimulation::Response> response)
{
  // Hold the lock across the run/exitrequest checks and the fetch_add so an abort cannot land between them.
  std::unique_lock<std::mutex> lock(steps_cv_mutex_);
  if (sim_->run)
  {
    response->success = false;
    response->message = "Cannot step simulation: simulation is not paused.";
    RCLCPP_WARN(get_logger(), "%s", response->message.c_str());
    return;
  }

  if (sim_->exitrequest.load())
  {
    response->success = false;
    response->message = "Cannot step simulation: simulation is shutting down.";
    RCLCPP_WARN(get_logger(), "%s", response->message.c_str());
    return;
  }

  if (request->steps == 0)
  {
    response->success = false;
    response->message = "Number of steps must be positive, got: 0";
    RCLCPP_WARN(get_logger(), "%s", response->message.c_str());
    return;
  }

  // Reset the divergence/interrupt flags and queue steps.
  step_diverged_.store(false);
  steps_interrupted_.store(false);
  pending_steps_.fetch_add(request->steps);

  // Block until all steps are executed or the timeout expires.
  // Timeout: at least 30 s, or 10 ms per step (whichever is larger).
  const auto timeout =
      std::chrono::milliseconds(std::max(static_cast<uint64_t>(30000), static_cast<uint64_t>(request->steps) * 10));

  const bool completed = steps_cv_.wait_for(lock, timeout, [this] { return pending_steps_.load() == 0; });

  if (!completed)
  {
    // Drop the unfinished steps; mark any in-flight step aborted so it cannot decrement a newer request.
    pending_steps_.store(0);
    step_aborted_.store(true);
    response->success = false;
    response->message = "Timeout waiting for " + std::to_string(request->steps) + " simulation step(s).";
    RCLCPP_WARN(get_logger(), "%s", response->message.c_str());
  }
  else if (steps_interrupted_.load())
  {
    response->success = false;
    response->message = "Steps aborted: simulation was resumed while steps were pending.";
    RCLCPP_WARN(get_logger(), "%s", response->message.c_str());
  }
  else if (step_diverged_.load())
  {
    response->success = false;
    response->message = "Steps aborted: simulation diverged.";
    RCLCPP_WARN(get_logger(), "%s", response->message.c_str());
  }
  else
  {
    response->success = true;
    response->message = "Completed " + std::to_string(request->steps) + " simulation step(s).";
    RCLCPP_DEBUG(get_logger(), "%s", response->message.c_str());
  }
}

int MujocoSimulation::frame_body_id(const std::string& frame_id) const
{
  if (frame_id.empty())
  {
    return -1;
  }
  return mj_name2id(mj_model_, mjOBJ_BODY, frame_id.c_str());
}

bool MujocoSimulation::validate_frame_id(const std::string& frame_id, const std::string& field_label,
                                         std::string& error_message) const
{
  if (!frame_id.empty() && frame_body_id(frame_id) == -1)
  {
    error_message = "Unknown " + field_label + " frame_id body name: '" + frame_id + "'.";
    return false;
  }
  return true;
}

int MujocoSimulation::find_free_joint_id(int body_id) const
{
  // A body's joints are contiguous from body_jntadr, and a free joint is the only joint its body
  // can carry, so this inspects one entry rather than scanning all njnt joints.
  const int first_joint = mj_model_->body_jntadr[body_id];
  const int num_joints = mj_model_->body_jntnum[body_id];
  for (int j = first_joint; j >= 0 && j < first_joint + num_joints; ++j)
  {
    if (mj_model_->jnt_type[j] == mjJNT_FREE)
    {
      return j;
    }
  }
  return -1;
}

bool MujocoSimulation::validate_free_joint_states(
    const std::vector<mujoco_ros2_control_msgs::msg::FreeJointState>& free_joints, std::string& error_message)
{
  for (size_t i = 0; i < free_joints.size(); ++i)
  {
    const mujoco_ros2_control_msgs::msg::FreeJointState& state = free_joints[i];
    // Only built when an entry is rejected, which is why this is a lambda and not a string.
    const auto fail = [&](const std::string& reason) {
      error_message = "Entry " + std::to_string(i) + " ('" + state.name + "'): " + reason;
      return false;
    };

    const int body_id = mj_name2id(mj_model_, mjOBJ_BODY, state.name.c_str());
    if (body_id == -1)
    {
      return fail("Unknown body name.");
    }

    if (find_free_joint_id(body_id) == -1)
    {
      return fail("Body is not driven by a free joint.");
    }

    std::string frame_error;
    if (!validate_frame_id(state.pose.header.frame_id, "pose", frame_error) ||
        !validate_frame_id(state.twist.header.frame_id, "twist", frame_error))
    {
      return fail(frame_error);
    }
  }
  return true;
}

void MujocoSimulation::apply_free_joint_states(
    const std::vector<mujoco_ros2_control_msgs::msg::FreeJointState>& free_joints)
{
  for (const mujoco_ros2_control_msgs::msg::FreeJointState& state : free_joints)
  {
    const int body_id = mj_name2id(mj_model_, mjOBJ_BODY, state.name.c_str());
    const int joint_id = find_free_joint_id(body_id);
    // qpos layout is position then orientation in (w, x, y, z), MuJoCo's convention; qvel is
    // linear then angular velocity.
    mjtNum* qpos = mj_data_->qpos + mj_model_->jnt_qposadr[joint_id];
    mjtNum* qvel = mj_data_->qvel + mj_model_->jnt_dofadr[joint_id];

    const mjtNum rel_pos[3] = { state.pose.pose.position.x, state.pose.pose.position.y, state.pose.pose.position.z };
    const mjtNum rel_quat[4] = { state.pose.pose.orientation.w, state.pose.pose.orientation.x,
                                 state.pose.pose.orientation.y, state.pose.pose.orientation.z };
    const mjtNum rel_linvel[3] = { state.twist.twist.linear.x, state.twist.twist.linear.y, state.twist.twist.linear.z };
    const mjtNum rel_angvel[3] = { state.twist.twist.angular.x, state.twist.twist.angular.y,
                                   state.twist.twist.angular.z };

    // Frame poses come from xpos/xquat, which only change when kinematics runs, so earlier
    // entries' qpos/qvel writes cannot affect later entries' frame resolution.
    const int pose_frame_body_id = frame_body_id(state.pose.header.frame_id);
    if (pose_frame_body_id == -1)
    {
      mju_copy3(qpos, rel_pos);
      mju_copy4(qpos + 3, rel_quat);
    }
    else
    {
      mju_mulPose(qpos, qpos + 3, mj_data_->xpos + 3 * pose_frame_body_id, mj_data_->xquat + 4 * pose_frame_body_id,
                  rel_pos, rel_quat);
    }

    const int twist_frame_body_id = frame_body_id(state.twist.header.frame_id);
    if (twist_frame_body_id == -1)
    {
      mju_copy3(qvel, rel_linvel);
      mju_copy3(qvel + 3, rel_angvel);
    }
    else
    {
      // The reference body's own velocity is not added, only its orientation.
      const mjtNum* twist_frame_quat = mj_data_->xquat + 4 * twist_frame_body_id;
      mju_rotVecQuat(qvel, rel_linvel, twist_frame_quat);
      mju_rotVecQuat(qvel + 3, rel_angvel, twist_frame_quat);
    }
  }
}

bool MujocoSimulation::validate_joint_state_overrides(const sensor_msgs::msg::JointState& joint_state,
                                                      std::string& error_message)
{
  const size_t num_joints = joint_state.name.size();
  if (!joint_state.effort.empty())
  {
    error_message = "Joint state effort is not supported; leave 'effort' empty.";
    return false;
  }
  // Both value arrays are optional, but a non-empty one must line up with 'name'.
  const auto check_length = [&](const char* field, size_t size) {
    if (size == 0 || size == num_joints)
    {
      return true;
    }
    error_message = std::string("Joint state '") + field + "' has " + std::to_string(size) +
                    " entries but 'name' has " + std::to_string(num_joints) + "; it must be empty or the same length.";
    return false;
  };
  if (!check_length("position", joint_state.position.size()) || !check_length("velocity", joint_state.velocity.size()))
  {
    return false;
  }

  for (size_t i = 0; i < num_joints; ++i)
  {
    const std::string& name = joint_state.name[i];
    // Only built when an entry is rejected, which is why this is a lambda and not a string.
    const auto fail = [&](const std::string& reason) {
      error_message = "Entry " + std::to_string(i) + " ('" + name + "'): " + reason;
      return false;
    };

    const int joint_id = mj_name2id(mj_model_, mjOBJ_JOINT, name.c_str());
    if (joint_id == -1)
    {
      return fail("Unknown joint name.");
    }
    const int joint_type = mj_model_->jnt_type[joint_id];
    if (joint_type != mjJNT_HINGE && joint_type != mjJNT_SLIDE)
    {
      // Ball and other multi-DOF joints have no home in either field: one scalar per name cannot
      // express them, and they are not free-joint bodies either.
      fail("Not a single-DOF (hinge or slide) joint.");
      if (joint_type == mjJNT_FREE)
      {
        error_message += " Free joints are set through 'state_overrides.free_joints' by body name.";
      }
      return false;
    }
  }
  return true;
}

void MujocoSimulation::apply_joint_state_overrides(const sensor_msgs::msg::JointState& joint_state)
{
  for (size_t i = 0; i < joint_state.name.size(); ++i)
  {
    const int joint_id = mj_name2id(mj_model_, mjOBJ_JOINT, joint_state.name[i].c_str());
    if (!joint_state.position.empty())
    {
      mj_data_->qpos[mj_model_->jnt_qposadr[joint_id]] = joint_state.position[i];
    }
    if (!joint_state.velocity.empty())
    {
      mj_data_->qvel[mj_model_->jnt_dofadr[joint_id]] = joint_state.velocity[i];
    }
  }
}

void MujocoSimulation::abort_pending_steps(bool diverged)
{
  uint32_t pending;
  {
    // It is possible that the notify can land between the check and block, so we hold onto
    // the lock to make sure that doesn't happen.
    const std::lock_guard<std::mutex> lock(steps_cv_mutex_);
    pending = pending_steps_.exchange(0);
    step_aborted_.store(true);
    if (pending > 0)
    {
      (diverged ? step_diverged_ : steps_interrupted_).store(true);
    }
  }
  if (pending > 0)
  {
    RCLCPP_WARN(get_logger(), "Aborting %u pending simulation step(s).", pending);
    steps_cv_.notify_all();
  }
}

bool MujocoSimulation::set_free_joint_states(
    const std::vector<mujoco_ros2_control_msgs::msg::FreeJointState>& free_joints, std::string& error_message)
{
  const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);

  // Nothing to write, and nothing worth republishing a snapshot for.
  if (free_joints.empty())
  {
    return true;
  }

  // Validate everything before writing anything, so a single invalid entry leaves mj_data_
  // untouched.
  if (!validate_free_joint_states(free_joints, error_message))
  {
    RCLCPP_WARN(get_logger(), "%s", error_message.c_str());
    return false;
  }

  apply_free_joint_states(free_joints);

  refresh_data_snapshot();
  publish_control_state();
  mj_forward(mj_model_, mj_data_);
  return true;
}

void MujocoSimulation::set_free_joint_state_callback(
    const std::shared_ptr<mujoco_ros2_control_msgs::srv::SetFreeJointState::Request> request,
    std::shared_ptr<mujoco_ros2_control_msgs::srv::SetFreeJointState::Response> response)
{
  std::string error_message;
  response->success = set_free_joint_states(request->free_joints, error_message);
  if (response->success)
  {
    response->message = "Successfully set free joint state for " + std::to_string(request->free_joints.size()) +
                        " bod" + (request->free_joints.size() == 1 ? "y" : "ies") + ".";
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
  }
  else
  {
    response->message = error_message;
    RCLCPP_WARN(get_logger(), "%s", response->message.c_str());
  }
}

void MujocoSimulation::copy_physics_model(mjModel*& destination)
{
  const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);
  destination = mj_copyModel(destination, mj_model_);
}

void MujocoSimulation::overwrite_physics_data(mjData* source)
{
  const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);
  mj_copyData(mj_data_, mj_model_, source);
  refresh_data_snapshot();
  publish_control_state();
}

void MujocoSimulation::copy_physics_data(mjData*& destination)
{
  if (destination == nullptr)
  {
    destination = mj_makeData(mj_model_);
  }

  const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);
  // Authoritative copies also refresh the snapshots, so that snapshot readers immediately see
  // any direct mj_data_ manipulation the caller performed before this call (e.g. during setup).
  refresh_data_snapshot();
  publish_control_state();
  mj_copyData(destination, mj_model_, mj_data_);
}

mjData* MujocoSimulation::acquire_data_snapshot()
{
  {
    const std::lock_guard<std::mutex> lock(data_exchange_mutex_);
    if (snapshot_ready_)
    {
      // Take ownership of the completed snapshot and recycle the previous one back to the
      // producer. O(1): the consumer never copies and never waits on a fill.
      std::swap(snapshot_write_, snapshot_read_);
      snapshot_ready_ = false;
    }
  }

  // Ask the physics loop for a fresh snapshot now that this one has been consumed.
  // Data is therefore at most one consumer period + one physics batch old, while the
  // expensive refresh runs at the aggregate consumer rate instead of every batch.
  snapshot_refresh_requested_.store(true, std::memory_order_release);
  return snapshot_read_;
}

void MujocoSimulation::apply_control_data(mjData* control_data)
{
  const std::lock_guard<std::mutex> lock(control_staging_mutex_);
  mju_copy(ctrl_staged_.data(), control_data->ctrl, static_cast<int>(mj_model_->nu));
  mju_copy(qfrc_applied_staged_.data(), control_data->qfrc_applied, static_cast<int>(mj_model_->nv));
  control_inputs_staged_ = true;
}

void MujocoSimulation::refresh_data_snapshot()
{
  {
    // Reclaim the producer-side buffer. Once snapshot_ready_ is lowered the consumer can no
    // longer swap it away mid-fill, so the copy below can safely run outside the lock.
    const std::lock_guard<std::mutex> lock(data_exchange_mutex_);
    snapshot_ready_ = false;
  }

  // Scene-sized copy, paid by the producer, outside any shared lock.
  // Writers are serialized by the sim mutex and the consumer never touches snapshot_write_.
  mj_copyData(snapshot_write_, mj_model_, mj_data_);

  const std::lock_guard<std::mutex> lock(data_exchange_mutex_);
  snapshot_ready_ = true;
}

void MujocoSimulation::publish_control_state()
{
  const std::lock_guard<std::mutex> lock(control_state_mutex_);
  control_state_.time = mj_data_->time;
  control_state_.qpos.assign(mj_data_->qpos, mj_data_->qpos + mj_model_->nq);
  control_state_.qvel.assign(mj_data_->qvel, mj_data_->qvel + mj_model_->nv);
  control_state_.act.assign(mj_data_->act, mj_data_->act + mj_model_->na);
  control_state_.qfrc_actuator.assign(mj_data_->qfrc_actuator, mj_data_->qfrc_actuator + mj_model_->nv);
  control_state_.sensordata.assign(mj_data_->sensordata, mj_data_->sensordata + mj_model_->nsensordata);
  control_state_.ctrl.assign(mj_data_->ctrl, mj_data_->ctrl + mj_model_->nu);
}

void MujocoSimulation::copy_control_state(ControlState& destination)
{
  const std::lock_guard<std::mutex> lock(control_state_mutex_);
  destination = control_state_;
}

void MujocoSimulation::apply_staged_control_inputs()
{
  const std::lock_guard<std::mutex> lock(control_staging_mutex_);

  // Only apply ctrl / qfrc_applied once the hw interface has staged control inputs,
  // so that initial or reset values in mj_data_ are not overwritten with zeros.
  if (control_inputs_staged_)
  {
    mju_copy(mj_data_->ctrl, ctrl_staged_.data(), static_cast<int>(mj_model_->nu));
    mju_copy(mj_data_->qfrc_applied, qfrc_applied_staged_.data(), static_cast<int>(mj_model_->nv));
  }
}

void MujocoSimulation::wait_for_control()
{
  {
    const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);
    // RK4 evaluates the forces several times per step, so its steps cannot be split
    if (!control_gate_.is_open(mj_data_->time) && mj_model_->opt.integrator != mjINT_RK4)
    {
      mj_step1(mj_model_, mj_data_);
      started_step_state_.resize(static_cast<size_t>(mj_stateSize(mj_model_, kStartedStepState)));
      mj_getState(mj_model_, mj_data_, started_step_state_.data(), kStartedStepState);
      step_started_ = true;
    }
  }

  // The viewer or a service may change the time during the wait, so it is read again in every iteration
  const auto read_sim_time = [this]() {
    const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);
    return mj_data_->time;
  };
  const auto give_up_time = mj::Simulate::Clock::now() + control_timeout_;
  while ((sim_->run || pending_steps_.load() > 0) &&
         !control_gate_.wait_until_open(read_sim_time(), kClockRepeatPeriod) && !sim_->exitrequest.load())
  {
    if (control_timeout_.count() > 0.0 && mj::Simulate::Clock::now() >= give_up_time)
    {
      RCLCPP_WARN(get_logger(), "No command from the control loop for %.3f s, running the simulation without waiting.",
                  control_timeout_.count());
      control_gate_.release();
      return;
    }
    const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);
    publish_clock();
  }
}

void MujocoSimulation::step()
{
  apply_staged_control_inputs();
  pre_step_callback_(mj_data_);

  bool can_finish_step = std::exchange(step_started_, false);
  if (can_finish_step)
  {
    // The viewer, a service or a plugin may have changed the state since
    current_state_.resize(started_step_state_.size());
    mj_getState(mj_model_, mj_data_, current_state_.data(), kStartedStepState);
    can_finish_step = current_state_ == started_step_state_;
  }
  if (can_finish_step)
  {
    mj_step2(mj_model_, mj_data_);
  }
  else
  {
    mj_step(mj_model_, mj_data_);
  }
  mj_data_->time = nearest_step_time(mj_data_->time, mj_model_->opt.timestep);
}

// simulate in background thread (while rendering in main thread)
void MujocoSimulation::physics_loop()
{
  // cpu-sim synchronization point
  std::chrono::time_point<mj::Simulate::Clock> sync_cpu;
  mjtNum syncSim = 0;

  // Wall time at which the next step is due
  auto step_due = mj::Simulate::Clock::now();

  // Track previous simulation time to detect UI-triggered resets
  mjtNum prevSimTime = 0;

  // run until asked to exit
  while (!sim_->exitrequest.load())
  {
    // sleep until the next step is due, or yield, to let main thread run
    //  yield results in busy wait - which has better timing but kills battery life
    if (sim_->run && sim_->busywait)
    {
      std::this_thread::yield();
    }
    else if (sim_->run)
    {
      std::this_thread::sleep_until(
          physics_loop_wake_time(mj::Simulate::Clock::now(), step_due, mj_model_->opt.timestep));
    }
    else
    {
      std::this_thread::sleep_for(physics_loop_sleep_duration(mj_model_->opt.timestep));
    }

    if (sim_->run || pending_steps_.load() > 0)
    {
      wait_for_control();
    }

    {
      // lock the sim mutex during the update
      const std::unique_lock<std::recursive_mutex> lock(*sim_mutex_);

      // Detect if a reset occurred via the UI (Sync() processed pending_.reset)
      // This is detected by simulation time jumping backwards to near-zero
      // The render loop's Sync() calls mj_resetData() which resets time to 0
      if (mj_model_ && mj_data_ && prevSimTime > 0.1 && mj_data_->time < 0.01)
      {
        RCLCPP_DEBUG(get_logger(), "UI reset detected (time jumped from %.3f to %.3f), applying initial state...",
                     prevSimTime, mj_data_->time);

        // Restore simulation time before reset_world_state saves it
        mj_data_->time = prevSimTime;

        // Apply initial state using common method
        reset_world_state(true);

        // Force speed_changed to re-sync timing
        sim_->speed_changed = true;

        RCLCPP_INFO(get_logger(), "Successfully applied initial state after UI reset.");
      }

      // run only if model is present
      if (mj_model_)
      {
        // running (ie, not paused)
        if (sim_->run)
        {
          // If the sim was unpaused while a StepSimulation call was in progress,
          // abort the remaining pending steps so the service call unblocks cleanly.
          // Lock-free check first: this runs every tick and pending_steps_ is almost always 0 here.
          if (pending_steps_.load(std::memory_order_relaxed) > 0)
          {
            abort_pending_steps(false);
          }

          if (snapshot_refresh_requested_.exchange(false, std::memory_order_acq_rel))
          {
            refresh_data_snapshot();
          }

          bool stepped = false;

          // record cpu time at start of iteration
          const auto start_cpu = mj::Simulate::Clock::now();

          // longest time to keep stepping before other threads get a chance to take the lock
          const Seconds refreshTime(kSimRefreshFraction / sim_->refresh_rate);

          // elapsed CPU and simulation time since last sync
          const auto elapsed_cpu = start_cpu - sync_cpu;
          auto elapsedSim = mj_data_->time - syncSim;

          // Ordinarily the speed factor for the simulation is pulled from the sim UI. However, this is
          // overridable by setting the "sim_speed_factor" parameter in the hardware info.
          // If that parameter is set, then we ignore whatever slowdown has been requested from the UI.
          double speedFactor = sim_speed_factor_ < 0 ? (100.0 / sim_->percentRealTime[sim_->real_time_index]) :
                                                       (1.0 / sim_speed_factor_);

          // misalignment condition: distance from target sim time is bigger
          // than syncmisalign
          bool misaligned = std::abs(Seconds(elapsed_cpu).count() / speedFactor - elapsedSim) > kSyncMisalign;

          // out-of-sync (for any reason): reset sync times, step
          // The check made before taking the lock is not enough: the simulation may have been resumed or changed since.
          if (control_gate_.is_open(mj_data_->time) &&
              (elapsedSim < 0 || elapsed_cpu.count() < 0 || sync_cpu.time_since_epoch().count() == 0 || misaligned ||
               sim_->speed_changed))
          {
            // re-sync
            sync_cpu = start_cpu;
            syncSim = mj_data_->time;
            sim_->speed_changed = false;

            step();

            // Publish the per-step control state before the clock tick,
            // so consumers woken by this tick read state synchronous with that sim time.
            publish_control_state();
            publish_clock();

            const char* message = Diverged(mj_model_->opt.disableflags, mj_data_);
            if (message)
            {
              sim_->run = 0;
              mju::strcpy_arr(sim_->load_error, message);
            }
            else
            {
              stepped = true;
              step_count_.fetch_add(1);
            }
          }

          // in-sync: step until ahead of cpu
          else
          {
            bool measured = false;
            mjtNum prevSim = mj_data_->time;

            // step while sim lags behind cpu and within refreshTime.
            auto current_cpu = mj::Simulate::Clock::now();
            while (Seconds((mj_data_->time - syncSim) * speedFactor) < current_cpu - sync_cpu &&
                   current_cpu - start_cpu < refreshTime && control_gate_.is_open(mj_data_->time))
            {
              // measure slowdown before first step
              if (!measured && elapsedSim)
              {
                sim_->measured_slowdown =
                    static_cast<float>(std::chrono::duration<double>(elapsed_cpu).count() / elapsedSim);
                measured = true;
              }
// inject noise
// Use mjVERSION_HEADER and if it is greater than 337 then do one thing or another
// Needed due to
// https://github.com/google-deepmind/mujoco/commit/401bf431b8b0fe6e0a619412a607b5135dc4ded4#diff-3dc22ceeebd71304c41d349c6d273bda172ea88ff49c772dbdcf51b9b19bbd33R2943
#if mjVERSION_HEADER < 337
              sim_->InjectNoise();
#else
              sim_->InjectNoise(-1);
#endif
              step();

              // Publish the per-step control state before the clock tick (see above)
              publish_control_state();
              publish_clock();

              const char* message = Diverged(mj_model_->opt.disableflags, mj_data_);
              if (message)
              {
                sim_->run = 0;
                mju::strcpy_arr(sim_->load_error, message);
              }
              else
              {
                stepped = true;
                step_count_.fetch_add(1);
              }

              // break if reset
              if (mj_data_->time < prevSim)
              {
                break;
              }

              // Update current CPU time for next iteration
              current_cpu = mj::Simulate::Clock::now();
            }
          }

          const auto end_cpu = mj::Simulate::Clock::now();
          if (end_cpu - start_cpu < refreshTime)
          {
            step_due = sync_cpu + std::chrono::duration_cast<mj::Simulate::Clock::duration>(
                                      Seconds((mj_data_->time - syncSim) * speedFactor));
          }
          else
          {
            // The batch ran out of time and is still behind: release the lock long enough for the other threads.
            step_due = end_cpu + physics_loop_sleep_duration(mj_model_->opt.timestep);
          }

          // save current state to history buffer
          if (stepped)
          {
            apply_staged_control_inputs();
            sim_->AddToHistory();
            update_sim_display();
          }
        }

        // paused
        else
        {
          // Translate keyboard 'S' presses into single pending steps.
          if (keyboard_step_requested_.exchange(false))
          {
            pending_steps_.fetch_add(1);
          }

          // Merge staged actuator commands even while paused, so a queued step (and the
          // viewer's display of ctrl) reflects the latest commands.
          apply_staged_control_inputs();

          // Execute one pending step per physics loop iteration, so that the lock is released between steps.
          if (pending_steps_.load() > 0 && control_gate_.is_open(mj_data_->time))
          {
            step_aborted_.store(false);
            step();
            publish_control_state();
            publish_clock();

            const char* message = Diverged(mj_model_->opt.disableflags, mj_data_);
            if (message)
            {
              abort_pending_steps(true);
              mju::strcpy_arr(sim_->load_error, message);
            }
            else
            {
              sim_->AddToHistory();
              step_count_.fetch_add(1);
              {
                // Ensure we can never decrement past 0, which can happen if an abort zeros out the count
                const std::lock_guard<std::mutex> steps_lock(steps_cv_mutex_);
                // A step aborted mid-flight must not decrement a newer request's count
                if (!step_aborted_.load() && pending_steps_.load() > 0 && pending_steps_.fetch_sub(1) == 1)
                {
                  steps_cv_.notify_all();
                }
              }
              update_sim_display();
            }
          }
          else
          {
            mj_forward(mj_model_, mj_data_);
            sim_->speed_changed = true;
            update_sim_display();
          }

          // The last step may have been too early for its message
          if (clock_message_pending_)
          {
            publish_clock();
          }

          // Keep the snapshots in sync while paused so reads reflect steps and UI edits
          if (snapshot_refresh_requested_.exchange(false, std::memory_order_acq_rel))
          {
            refresh_data_snapshot();
          }
          publish_control_state();
        }

        // Update previous simulation time for next iteration
        if (mj_data_)
        {
          prevSimTime = mj_data_->time;
        }
      }
    }  // release std::lock_guard<std::mutex>
  }
}

bool MujocoSimulation::update_control_clock(const rclcpp::Time& time)
{
  if (!control_clock_ || !control_clock_->ros_time_is_active())
  {
    return false;
  }

  // A message that is still on its way would set the clock back when it arrives
  const auto give_up_time = std::chrono::steady_clock::now() + kClockMessagePeriod;
  while (control_clock_->now().nanoseconds() < clock_message_time_)
  {
    if (std::chrono::steady_clock::now() >= give_up_time)
    {
      return false;
    }
    std::this_thread::yield();
  }

  const std::lock_guard<std::mutex> lock(control_clock_->get_clock_mutex());
  if (rcl_set_ros_time_override(control_clock_->get_clock_handle(), time.nanoseconds()) != RCL_RET_OK)
  {
    rcl_reset_error();
    return false;
  }
  return true;
}

void MujocoSimulation::publish_clock()
{
  const rclcpp::Time sim_time = sim_time_to_ros(mj_data_->time);

  // Limit the rate on average, so that a step that comes slightly early at normal speed keeps its message
  const auto now = std::chrono::steady_clock::now();
  if (now + kClockMessagePeriod < next_clock_message_ && update_control_clock(sim_time))
  {
    clock_message_pending_ = true;
    return;
  }

  rosgraph_msgs::msg::Clock sim_time_msg;
  sim_time_msg.clock = sim_time;
// fixing for different naming convention on humble vs everything else
#if ROS_DISTRO_HUMBLE
  const bool published = clock_realtime_publisher_->tryPublish(sim_time_msg);
#else
  const bool published = clock_realtime_publisher_->try_publish(sim_time_msg);
#endif
  if (!published)
  {
    // The control loop may be waiting for exactly this time, so it must not depend on the dropped message
    ++dropped_clock_messages_;
    clock_message_pending_ = true;
    update_control_clock(sim_time);
    return;
  }
  next_clock_message_ = std::max(now, next_clock_message_) + kClockMessagePeriod;
  clock_message_pending_ = false;
  clock_message_time_ = sim_time.nanoseconds();
}

void MujocoSimulation::update_sim_display()
{
  if (headless_)
  {
    return;
  }

  // Lock-free handoff to the render thread, which swaps user_texts_new_ without
  // holding sim_->mtx (Simulate::Render runs outside the lock). newtextrequest is
  // the single-producer/single-consumer flag: 0 = physics may write, 1 = render
  // may consume. Skip if the last update hasn't been consumed yet.
  if (sim_->newtextrequest.load(std::memory_order_acquire) != 0)
  {
    return;
  }

  // Desired speed: from parameter override when set, otherwise from the UI slider.
  const double desired_pct = sim_speed_factor_ < 0 ? static_cast<double>(sim_->percentRealTime[sim_->real_time_index]) :
                                                     sim_speed_factor_ * 100.0;

  // Actual speed: measured_slowdown = CPU_time / sim_time, so speed = 100 / slowdown.
  // Falls back to 0 while paused (slowdown stays at its last measured value but we
  // suppress the display when there is no forward progress).
  const double actual_pct = sim_->run ? (100.0 / sim_->measured_slowdown) : 0.0;

  // mj_data_ is owned by this (the physics) thread, so reading time/ncon needs no extra locking.
  // Contacts surface why the sim slows down: a spike here usually explains a drop in actual speed.
  const auto [title, content] =
      compose_sim_display_text(sim_->run, step_count_.load(), mj_data_->time, desired_pct, actual_pct, mj_data_->ncon);

  sim_->user_texts_new_.clear();
  sim_->user_texts_new_.emplace_back(mjFONT_NORMAL, mjGRID_TOPRIGHT, title, content);

  // Publish only after the vector is fully written; the release store pairs with
  // the render thread's load.
  sim_->newtextrequest.store(1, std::memory_order_release);
}

}  // namespace mujoco_ros2_control
