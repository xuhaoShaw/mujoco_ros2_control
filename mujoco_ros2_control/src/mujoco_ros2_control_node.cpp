// Copyright (c) 2025 Sangtaek Lee
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include <thread>
#include <csignal>
#include <memory>

#include "rclcpp/rclcpp.hpp"

// MuJoCo Simulate (official UI) - includes PhysicsThread
#include "mujoco_utils.hpp"

#include "mujoco_ros2_control/mujoco_cameras.hpp"
#include "mujoco_ros2_control/mujoco_ros2_control.hpp"

// Global simulate instance
std::unique_ptr<mj::Simulate> g_sim = nullptr;

// Global control instance
std::unique_ptr<mujoco_ros2_control::MujocoRos2Control> g_control = nullptr;

// Global cameras instance
std::unique_ptr<mujoco_ros2_control::MujocoCameras> g_cameras = nullptr;

// Global ROS2 node
std::shared_ptr<rclcpp::Node> g_node = nullptr;

// Control thread function
void ControlThread()
{
  while (rclcpp::ok() && g_sim && !g_sim->exitrequest.load())
  {
    // Only run control when simulation is running
    if (g_sim->run && g_control && m && d)
    {
      // Lock mutex for thread safety
      const std::lock_guard<std::recursive_mutex> lock(g_sim->mtx);
      g_control->update();
    }
    // Sleep to match control rate (~500Hz typical)
    std::this_thread::sleep_for(std::chrono::microseconds(2000));
  }
}

// Signal handler
void signalHandler(int signum)
{
  std::printf("\nReceived signal %d, exiting...\n", signum);
  if (g_sim)
  {
    g_sim->exitrequest.store(1);
  }
  rclcpp::shutdown();
}

// main function
int main(int argc, char **argv)
{
  // Install signal handler
  std::signal(SIGINT, signalHandler);

  // Initialize ROS2
  rclcpp::init(argc, (const char**)argv);

  // Create ROS2 node
  g_node = std::make_shared<rclcpp::Node>(
    "mujoco_ros2_control_node",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  RCLCPP_INFO(g_node->get_logger(), "Initializing mujoco_ros2_control node...");

  // Get model path from parameter
  std::string model_path;
  try
  {
    model_path = g_node->get_parameter("mujoco_model_path").as_string();
  }
  catch (const rclcpp::exceptions::ParameterNotDeclaredException& e)
  {
    RCLCPP_ERROR(g_node->get_logger(), "Parameter 'mujoco_model_path' not set!");
    return 1;
  }

  RCLCPP_INFO(g_node->get_logger(), "Loading model: %s", model_path.c_str());

  // Print MuJoCo version
  RCLCPP_INFO(g_node->get_logger(), "MuJoCo version: %s", mj_versionString());

  // Create camera, option, and perturbation structures
  mjvCamera cam;
  mjvOption opt;
  mjvPerturb pert;
  mjv_defaultCamera(&cam);
  mjv_defaultOption(&opt);
  mjv_defaultPerturb(&pert);

  // Create Simulate object with official UI
  g_sim = std::make_unique<mj::Simulate>(
    std::make_unique<mj::GlfwAdapter>(),
    &cam, &opt, &pert, /* is_passive = */ false);

  // Start physics thread (uses PhysicsThread from mujoco_utils.hpp)
  std::thread physics_thread(PhysicsThread, g_sim.get(), model_path.c_str());

  // Wait for model to be loaded
  RCLCPP_INFO(g_node->get_logger(), "Waiting for model to load...");
  while (!d)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (g_sim->exitrequest.load())
    {
      RCLCPP_ERROR(g_node->get_logger(), "Exit requested before model loaded");
      physics_thread.join();
      return 1;
    }
  }

  RCLCPP_INFO(g_node->get_logger(), "Model loaded successfully!");

  // Initialize MuJoCo control (after model is loaded)
  g_control = std::make_unique<mujoco_ros2_control::MujocoRos2Control>(g_node, m, d);
  g_control->init();
  RCLCPP_INFO(g_node->get_logger(), "MuJoCo ROS2 control initialized!");

  // Initialize cameras
  g_cameras = std::make_unique<mujoco_ros2_control::MujocoCameras>(g_node);
  g_cameras->init(m);
  RCLCPP_INFO(g_node->get_logger(), "MuJoCo cameras initialized!");

  // Start control thread
  RCLCPP_INFO(g_node->get_logger(), "Starting control thread...");
  std::thread control_thread(ControlThread);

  // Start ROS2 spin in background thread
  RCLCPP_INFO(g_node->get_logger(), "Starting ROS2 spin in background thread...");
  std::thread ros_thread([]() {
    rclcpp::spin(g_node);
  });

  // Run UI loop on main thread (blocking)
  RCLCPP_INFO(g_node->get_logger(), "Starting MuJoCo GUI...");
  RCLCPP_INFO(g_node->get_logger(), "Press SPACE to pause/resume, BACKSPACE to reset");
  g_sim->RenderLoop();

  // Cleanup (only reached after RenderLoop exits)
  RCLCPP_INFO(g_node->get_logger(), "Shutting down...");

  g_sim->exitrequest.store(1);
  rclcpp::shutdown();

  if (physics_thread.joinable()) physics_thread.join();
  if (control_thread.joinable()) control_thread.join();
  if (ros_thread.joinable()) ros_thread.join();

  if (g_cameras) { g_cameras->close(); g_cameras.reset(); }
  g_control.reset();
  g_sim.reset();

  return 0;
}
