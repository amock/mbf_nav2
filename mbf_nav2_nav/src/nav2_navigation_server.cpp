/*
 *  Copyright 2024
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *  1. Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *
 *  3. Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 */

#include "mbf_nav2_nav/nav2_navigation_server.h"

#include <algorithm>
#include <functional>
#include <sstream>

#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace
{
//! Helper function to format available plugin types
std::string stringVectorToString(const std::vector<std::string>& vec)
{
  std::stringstream s;
  s << "[";
  bool is_first = true;
  for (const auto& item : vec)
  {
    s << (is_first ? "" : ", ") << item;
    is_first = false;
  }
  s << "]";
  return s.str();
}

/*!
 * Helper function to reduce code duplication when loading plugins.
 * Tries loading as Nav2Core, then MBFNav2Core, then SimpleCore plugins.
 */
template<typename AbstractCorePluginType, typename Nav2CorePluginType, typename MBFNav2CorePluginType, typename SimpleCorePluginType>
typename AbstractCorePluginType::Ptr loadPlugin(
    const std::string& plugin_type,
    pluginlib::ClassLoader<Nav2CorePluginType>& nav2_plugin_loader,
    pluginlib::ClassLoader<MBFNav2CorePluginType>& mbf_nav2_plugin_loader,
    pluginlib::ClassLoader<SimpleCorePluginType>& simple_plugin_loader,
    const std::string& which_plugin_kind,
    rclcpp::Logger logger)
{
  const auto available_nav2_plugins = nav2_plugin_loader.getDeclaredClasses();
  const auto available_mbf_nav2_plugins = mbf_nav2_plugin_loader.getDeclaredClasses();
  const auto available_simple_plugins = simple_plugin_loader.getDeclaredClasses();

  typename AbstractCorePluginType::Ptr plugin_ptr;
  std::string plugin_name;

  // Try loading as nav2_core plugin first
  if (std::find(available_nav2_plugins.begin(), available_nav2_plugins.end(), plugin_type) != available_nav2_plugins.end())
  {
    try
    {
      plugin_ptr = std::dynamic_pointer_cast<AbstractCorePluginType>(nav2_plugin_loader.createSharedInstance(plugin_type));
      plugin_name = nav2_plugin_loader.getName(plugin_type);
      RCLCPP_DEBUG_STREAM(logger, "nav2_core-based " << which_plugin_kind << " plugin " << plugin_name << " loaded.");
    }
    catch (const pluginlib::PluginlibException& ex)
    {
      RCLCPP_ERROR_STREAM(logger, "Error while loading " << plugin_type << " as nav2_core " << which_plugin_kind << ": " << ex.what());
    }
  }
  // Try loading as mbf_nav2_core plugin
  else if (std::find(available_mbf_nav2_plugins.begin(), available_mbf_nav2_plugins.end(), plugin_type) != available_mbf_nav2_plugins.end())
  {
    try
    {
      plugin_ptr = std::dynamic_pointer_cast<AbstractCorePluginType>(mbf_nav2_plugin_loader.createSharedInstance(plugin_type));
      plugin_name = mbf_nav2_plugin_loader.getName(plugin_type);
      RCLCPP_DEBUG_STREAM(logger, "mbf_nav2_core-based " << which_plugin_kind << " plugin " << plugin_name << " loaded.");
    }
    catch (const pluginlib::PluginlibException& ex)
    {
      RCLCPP_ERROR_STREAM(logger, "Error while loading " << plugin_type << " as mbf_nav2_core " << which_plugin_kind << ": " << ex.what());
    }
  }
  // Try loading as simple_core plugin
  else if (std::find(available_simple_plugins.begin(), available_simple_plugins.end(), plugin_type) != available_simple_plugins.end())
  {
    try
    {
      plugin_ptr = std::dynamic_pointer_cast<AbstractCorePluginType>(simple_plugin_loader.createSharedInstance(plugin_type));
      plugin_name = simple_plugin_loader.getName(plugin_type);
      RCLCPP_DEBUG_STREAM(logger, "mbf_simple_core-based " << which_plugin_kind << " plugin " << plugin_name << " loaded.");
    }
    catch (const pluginlib::PluginlibException& ex)
    {
      RCLCPP_ERROR_STREAM(logger, "Error while loading " << plugin_type << " as simple " << which_plugin_kind << ": " << ex.what());
    }
  }
  else
  {
    RCLCPP_ERROR_STREAM(logger, "Failed to find the " << plugin_type << " " << which_plugin_kind << ". "
                                << "Are you sure it's properly registered and that the containing library is built? "
                                << "Registered nav2_core " << which_plugin_kind << "s: " << stringVectorToString(available_nav2_plugins)
                                << ". Registered mbf_nav2_core " << which_plugin_kind << "s: " << stringVectorToString(available_mbf_nav2_plugins)
                                << ". Registered simple " << which_plugin_kind << "s: " << stringVectorToString(available_simple_plugins));
  }

  return plugin_ptr;
}

}  // namespace

namespace mbf_nav2_nav
{
using namespace std::placeholders;

Nav2NavigationServer::~Nav2NavigationServer()
{
}

void Nav2NavigationServer::stop()
{
  AbstractNavigationServer::stop();
  
  RCLCPP_INFO(node_->get_logger(), "Deactivating costmaps for shutdown");
  if (global_costmap_ptr_)
  {
    global_costmap_ptr_->deactivate();
    global_costmap_ptr_->cleanup();
  }
  if (local_costmap_ptr_)
  {
    local_costmap_ptr_->deactivate();
    local_costmap_ptr_->cleanup();
  }
}

mbf_abstract_nav::AbstractPlannerExecution::Ptr Nav2NavigationServer::newPlannerExecution(
    const std::string& plugin_name,
    const mbf_abstract_core::AbstractPlanner::Ptr plugin_ptr)
{
  return std::make_shared<mbf_nav2_nav::Nav2PlannerExecution>(
      plugin_name, plugin_ptr, robot_info_, global_costmap_ptr_, node_);
}

mbf_abstract_nav::AbstractControllerExecution::Ptr Nav2NavigationServer::newControllerExecution(
    const std::string& plugin_name,
    const mbf_abstract_core::AbstractController::Ptr plugin_ptr)
{
  return std::make_shared<mbf_nav2_nav::Nav2ControllerExecution>(
      plugin_name, plugin_ptr, robot_info_, vel_pub_, goal_pub_,
      local_costmap_ptr_, node_);
}

mbf_abstract_nav::AbstractRecoveryExecution::Ptr Nav2NavigationServer::newRecoveryExecution(
    const std::string& plugin_name,
    const mbf_abstract_core::AbstractRecovery::Ptr plugin_ptr)
{
  return std::make_shared<mbf_nav2_nav::Nav2RecoveryExecution>(
      plugin_name, plugin_ptr, robot_info_, local_costmap_ptr_, node_);
}

mbf_abstract_core::AbstractPlanner::Ptr Nav2NavigationServer::loadPlannerPlugin(
    const std::string& planner_type)
{
  return loadPlugin<mbf_abstract_core::AbstractPlanner>(
      planner_type,
      nav2_planner_plugin_loader_,
      planner_plugin_loader_,
      simple_planner_plugin_loader_,
      "planner",
      node_->get_logger());
}

bool Nav2NavigationServer::initializePlannerPlugin(
    const std::string& name,
    const mbf_abstract_core::AbstractPlanner::Ptr& planner_ptr)
{
  RCLCPP_DEBUG_STREAM(node_->get_logger(), "Initialize planner \"" << name << "\".");

  // Try as nav2_core::GlobalPlanner
  auto nav2_planner_ptr = std::dynamic_pointer_cast<nav2_core::GlobalPlanner>(planner_ptr);
  if (nav2_planner_ptr)
  {
    if (!global_costmap_ptr_)
    {
      RCLCPP_FATAL(node_->get_logger(), "The global costmap pointer has not been initialized!");
      return false;
    }
    
    RCLCPP_INFO_STREAM(node_->get_logger(), "Initializing nav2_core planner: " << name);
    // Nav2 plugins expect a weak_ptr to LifecycleNode
    auto lifecycle_node = std::dynamic_pointer_cast<rclcpp_lifecycle::LifecycleNode>(node_);
    if (lifecycle_node)
    {
      nav2_planner_ptr->configure(lifecycle_node, name, tf_listener_ptr_, global_costmap_ptr_);
      nav2_planner_ptr->activate();
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Nav2 plugins require a LifecycleNode, but regular Node provided. "
                   "Nav2 core plugins cannot be used with this configuration. Use mbf_nav2_core or mbf_simple_core plugins instead.");
      return false;
    }
    return true;
  }

  // Try as mbf_nav2_core::Nav2Planner
  mbf_nav2_core::Nav2Planner::Ptr mbf_nav2_planner_ptr =
      std::dynamic_pointer_cast<mbf_nav2_core::Nav2Planner>(planner_ptr);
  if (mbf_nav2_planner_ptr)
  {
    if (!global_costmap_ptr_)
    {
      RCLCPP_FATAL(node_->get_logger(), "The global costmap pointer has not been initialized!");
      return false;
    }
    return mbf_nav2_planner_ptr->initialize(name, global_costmap_ptr_, node_);
  }

  // Try as mbf_simple_core::SimplePlanner
  mbf_simple_core::SimplePlanner::Ptr simple_planner_ptr =
      std::dynamic_pointer_cast<mbf_simple_core::SimplePlanner>(planner_ptr);
  if (simple_planner_ptr)
  {
    simple_planner_ptr->initialize(name, node_);
    return true;
  }

  RCLCPP_ERROR_STREAM(node_->get_logger(),
                     "Failed to initialize plugin " << name
                     << ". Not a nav2_core, mbf_nav2_core, or simple planner.");
  return false;
}

mbf_abstract_core::AbstractController::Ptr Nav2NavigationServer::loadControllerPlugin(
    const std::string& controller_type)
{
  return loadPlugin<mbf_abstract_core::AbstractController>(
      controller_type,
      nav2_controller_plugin_loader_,
      controller_plugin_loader_,
      simple_controller_plugin_loader_,
      "controller",
      node_->get_logger());
}

bool Nav2NavigationServer::initializeControllerPlugin(
    const std::string& name,
    const mbf_abstract_core::AbstractController::Ptr& controller_ptr)
{
  RCLCPP_DEBUG_STREAM(node_->get_logger(), "Initialize controller \"" << name << "\".");

  if (!tf_listener_ptr_)
  {
    RCLCPP_FATAL(node_->get_logger(), "The tf listener pointer has not been initialized!");
    return false;
  }

  // Try as nav2_core::Controller
  auto nav2_controller_ptr = std::dynamic_pointer_cast<nav2_core::Controller>(controller_ptr);
  if (nav2_controller_ptr)
  {
    if (!local_costmap_ptr_)
    {
      RCLCPP_FATAL(node_->get_logger(), "The local costmap pointer has not been initialized!");
      return false;
    }
    
    RCLCPP_INFO_STREAM(node_->get_logger(), "Initializing nav2_core controller: " << name);
    // Nav2 plugins expect a weak_ptr to LifecycleNode
    auto lifecycle_node = std::dynamic_pointer_cast<rclcpp_lifecycle::LifecycleNode>(node_);
    if (lifecycle_node)
    {
      nav2_controller_ptr->configure(lifecycle_node, name, tf_listener_ptr_, local_costmap_ptr_);
      nav2_controller_ptr->activate();
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Nav2 plugins require a LifecycleNode, but regular Node provided. "
                   "Nav2 core plugins cannot be used with this configuration. Use mbf_nav2_core or mbf_simple_core plugins instead.");
      return false;
    }
    RCLCPP_DEBUG_STREAM(node_->get_logger(), "Controller plugin \"" << name << "\" initialized.");
    return true;
  }

  // Try as mbf_nav2_core::Nav2Controller
  mbf_nav2_core::Nav2Controller::Ptr mbf_nav2_controller_ptr =
      std::dynamic_pointer_cast<mbf_nav2_core::Nav2Controller>(controller_ptr);
  if (mbf_nav2_controller_ptr)
  {
    if (!local_costmap_ptr_)
    {
      RCLCPP_FATAL(node_->get_logger(), "The local costmap pointer has not been initialized!");
      return false;
    }

    mbf_nav2_controller_ptr->initialize(name, tf_listener_ptr_, local_costmap_ptr_, node_);
    RCLCPP_DEBUG_STREAM(node_->get_logger(), "Controller plugin \"" << name << "\" initialized.");
    return true;
  }

  // Try as mbf_simple_core::SimpleController
  mbf_simple_core::SimpleController::Ptr simple_controller_ptr =
      std::dynamic_pointer_cast<mbf_simple_core::SimpleController>(controller_ptr);
  if (simple_controller_ptr)
  {
    simple_controller_ptr->initialize(name, tf_listener_ptr_, node_);
    RCLCPP_DEBUG_STREAM(node_->get_logger(), "Controller plugin \"" << name << "\" initialized.");
    return true;
  }

  RCLCPP_ERROR_STREAM(node_->get_logger(),
                     "Failed to initialize plugin " << name
                     << ". Not a nav2_core, mbf_nav2_core, or simple controller.");
  return false;
}

mbf_abstract_core::AbstractRecovery::Ptr Nav2NavigationServer::loadRecoveryPlugin(
    const std::string& recovery_type)
{
  // Recovery behaviors: mbf_nav2_core and mbf_simple_core only (no nav2_core recovery yet)
  const auto available_mbf_nav2 = recovery_plugin_loader_.getDeclaredClasses();
  const auto available_simple = simple_recovery_plugin_loader_.getDeclaredClasses();

  mbf_abstract_core::AbstractRecovery::Ptr plugin_ptr;
  std::string plugin_name;

  if (std::find(available_mbf_nav2.begin(), available_mbf_nav2.end(), recovery_type) != available_mbf_nav2.end())
  {
    try
    {
      plugin_ptr = recovery_plugin_loader_.createSharedInstance(recovery_type);
      plugin_name = recovery_plugin_loader_.getName(recovery_type);
      RCLCPP_DEBUG_STREAM(node_->get_logger(), "mbf_nav2_core recovery behavior " << plugin_name << " loaded.");
    }
    catch (const pluginlib::PluginlibException& ex)
    {
      RCLCPP_ERROR_STREAM(node_->get_logger(),
                         "Error loading " << recovery_type << " as mbf_nav2_core recovery: " << ex.what());
    }
  }
  else if (std::find(available_simple.begin(), available_simple.end(), recovery_type) != available_simple.end())
  {
    try
    {
      plugin_ptr = simple_recovery_plugin_loader_.createSharedInstance(recovery_type);
      plugin_name = simple_recovery_plugin_loader_.getName(recovery_type);
      RCLCPP_DEBUG_STREAM(node_->get_logger(), "mbf_simple_core recovery behavior " << plugin_name << " loaded.");
    }
    catch (const pluginlib::PluginlibException& ex)
    {
      RCLCPP_ERROR_STREAM(node_->get_logger(),
                         "Error loading " << recovery_type << " as simple recovery: " << ex.what());
    }
  }
  else
  {
    RCLCPP_ERROR_STREAM(node_->get_logger(),
                       "Failed to find recovery behavior " << recovery_type << ". "
                       << "Registered mbf_nav2_core: " << stringVectorToString(available_mbf_nav2)
                       << ". Registered simple: " << stringVectorToString(available_simple));
  }

  return plugin_ptr;
}

bool Nav2NavigationServer::initializeRecoveryPlugin(
    const std::string& name,
    const mbf_abstract_core::AbstractRecovery::Ptr& behavior_ptr)
{
  RCLCPP_DEBUG_STREAM(node_->get_logger(), "Initialize recovery behavior \"" << name << "\".");

  if (!tf_listener_ptr_)
  {
    RCLCPP_FATAL(node_->get_logger(), "The tf listener pointer has not been initialized!");
    return false;
  }

  // Try as mbf_nav2_core::Nav2Recovery
  mbf_nav2_core::Nav2Recovery::Ptr mbf_nav2_recovery_ptr =
      std::dynamic_pointer_cast<mbf_nav2_core::Nav2Recovery>(behavior_ptr);
  if (mbf_nav2_recovery_ptr)
  {
    if (!local_costmap_ptr_)
    {
      RCLCPP_FATAL(node_->get_logger(), "The local costmap pointer has not been initialized!");
      return false;
    }

    mbf_nav2_recovery_ptr->initialize(name, tf_listener_ptr_, local_costmap_ptr_, node_);
    RCLCPP_DEBUG_STREAM(node_->get_logger(), "Recovery behavior plugin \"" << name << "\" initialized.");
    return true;
  }

  // Try as mbf_simple_core::SimpleRecovery
  mbf_simple_core::SimpleRecovery::Ptr simple_recovery_ptr =
      std::dynamic_pointer_cast<mbf_simple_core::SimpleRecovery>(behavior_ptr);
  if (simple_recovery_ptr)
  {
    simple_recovery_ptr->initialize(name, tf_listener_ptr_, node_);
    RCLCPP_DEBUG_STREAM(node_->get_logger(), "Recovery behavior plugin \"" << name << "\" initialized.");
    return true;
  }

  RCLCPP_ERROR_STREAM(node_->get_logger(),
                     "Failed to initialize plugin " << name
                     << ". Not a mbf_nav2_core or simple recovery behavior.");
  return false;
}

void Nav2NavigationServer::callServiceCheckPoseCost(
    std::shared_ptr<rmw_request_id_t> request_header,
    std::shared_ptr<mbf_msgs::srv::CheckPose::Request> request,
    std::shared_ptr<mbf_msgs::srv::CheckPose::Response> response)
{
  // TODO: Implement using costmap
  RCLCPP_WARN(node_->get_logger(), "CheckPoseCost service not yet implemented");
}

void Nav2NavigationServer::callServiceCheckPathCost(
    std::shared_ptr<rmw_request_id_t> request_header,
    std::shared_ptr<mbf_msgs::srv::CheckPath::Request> request,
    std::shared_ptr<mbf_msgs::srv::CheckPath::Response> response)
{
  // TODO: Implement using costmap
  RCLCPP_WARN(node_->get_logger(), "CheckPathCost service not yet implemented");
}

void Nav2NavigationServer::callServiceClearCostmaps(
    std::shared_ptr<rmw_request_id_t> request_header,
    std::shared_ptr<std_srvs::srv::Empty::Request> request,
    std::shared_ptr<std_srvs::srv::Empty::Response> response)
{
  std::lock_guard<std::mutex> lock(costmap_mutex_);
  
  RCLCPP_INFO(node_->get_logger(), "Clearing costmaps");
  
  if (global_costmap_ptr_)
  {
    global_costmap_ptr_->resetLayers();
  }
  
  if (local_costmap_ptr_)
  {
    local_costmap_ptr_->resetLayers();
  }
}

}  // namespace mbf_nav2_nav
