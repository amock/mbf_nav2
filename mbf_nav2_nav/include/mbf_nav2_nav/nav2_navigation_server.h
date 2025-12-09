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

#ifndef MBF_NAV2_NAV__NAV2_NAVIGATION_SERVER_H
#define MBF_NAV2_NAV__NAV2_NAVIGATION_SERVER_H

#include <mutex>
#include <memory>

#include <mbf_abstract_nav/abstract_navigation_server.h>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_core/global_planner.hpp>
#include <nav2_core/controller.hpp>

#include "nav2_controller_execution.h"
#include "nav2_planner_execution.h"
#include "nav2_recovery_execution.h"

#include <mbf_nav2_core/nav2_planner.h>
#include <mbf_nav2_core/nav2_controller.h>
#include <mbf_nav2_core/nav2_recovery.h>

#include <mbf_simple_core/simple_planner.h>
#include <mbf_simple_core/simple_controller.h>
#include <mbf_simple_core/simple_recovery.h>

#include <mbf_msgs/srv/check_path.hpp>
#include <mbf_msgs/srv/check_pose.hpp>
#include <std_srvs/srv/empty.hpp>
#include <rclcpp/rclcpp.hpp>

#include <pluginlib/class_loader.hpp>

namespace mbf_nav2_nav
{

/**
 * @brief The Nav2NavigationServer makes Move Base Flex work with Nav2 costmaps.
 * It combines the execution classes which use nav2_core/GlobalPlanner, nav2_core/Controller
 * and nav2_core recovery behaviors, as well as mbf_nav2_core and mbf_simple_core plugin interfaces.
 *
 * This server supports three types of plugins:
 * 1. nav2_core plugins (direct Nav2 plugins)
 * 2. mbf_nav2_core plugins (MBF plugins with Nav2 costmap support)
 * 3. mbf_simple_core plugins (simple MBF plugins without costmap dependency)
 *
 * @ingroup navigation_server nav2_server
 */
class Nav2NavigationServer : public mbf_abstract_nav::AbstractNavigationServer
{
public:
  typedef std::shared_ptr<nav2_costmap_2d::Costmap2DROS> CostmapPtr;
  typedef std::shared_ptr<Nav2NavigationServer> Ptr;

  /**
   * @brief Constructor
   * @param tf_listener_ptr Shared pointer to a common TransformListener
   * @param node Shared pointer to the ROS2 node (can be regular Node or LifecycleNode)
   */
  template<typename NodeT>
  Nav2NavigationServer(const TFPtr& tf_listener_ptr, const std::shared_ptr<NodeT>& node_in)
    : AbstractNavigationServer(tf_listener_ptr, rclcpp::Node::make_shared(
        node_in->get_name(),
        node_in->get_namespace(),
        rclcpp::NodeOptions().use_global_arguments(false)))
    , nav2_planner_plugin_loader_("nav2_core", "nav2_core::GlobalPlanner")
    , nav2_controller_plugin_loader_("nav2_core", "nav2_core::Controller")
    , planner_plugin_loader_("mbf_nav2_core", "mbf_nav2_core::Nav2Planner")
    , controller_plugin_loader_("mbf_nav2_core", "mbf_nav2_core::Nav2Controller")
    , recovery_plugin_loader_("mbf_nav2_core", "mbf_nav2_core::Nav2Recovery")
    , simple_planner_plugin_loader_("mbf_simple_core", "mbf_simple_core::SimplePlanner")
    , simple_controller_plugin_loader_("mbf_simple_core", "mbf_simple_core::SimpleController")
    , simple_recovery_plugin_loader_("mbf_simple_core", "mbf_simple_core::SimpleRecovery")
    , use_dedicated_thread_(true)
    , lifecycle_node_(node_in)
  {
    RCLCPP_INFO(lifecycle_node_->get_logger(), "Nav2NavigationServer constructor starting...");
    
    // Build full namespace for costmaps
    std::string node_namespace = std::string(lifecycle_node_->get_namespace());
    if (node_namespace.empty() || node_namespace == "/") {
      node_namespace = "/" + std::string(lifecycle_node_->get_name());
    } else {
      node_namespace = node_namespace + "/" + std::string(lifecycle_node_->get_name());
    }
    
    // Create global costmap for planners with dedicated thread
    RCLCPP_INFO(lifecycle_node_->get_logger(), "Creating global costmap in namespace: %s", node_namespace.c_str());
    try {
      global_costmap_ptr_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
          "global_costmap", node_namespace, "global_costmap", use_dedicated_thread_);
      RCLCPP_INFO(lifecycle_node_->get_logger(), "Global costmap created, now configuring...");
      global_costmap_ptr_->configure();
      RCLCPP_INFO(lifecycle_node_->get_logger(), "Global costmap configured successfully");
    } catch (const std::exception& e) {
      RCLCPP_ERROR(lifecycle_node_->get_logger(), "Failed to create/configure global costmap: %s", e.what());
      throw;
    }
    
    // Create local costmap for controllers and recovery behaviors with dedicated thread
    RCLCPP_INFO(lifecycle_node_->get_logger(), "Creating local costmap in namespace: %s", node_namespace.c_str());
    try {
      local_costmap_ptr_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
          "local_costmap", node_namespace, "local_costmap", use_dedicated_thread_);
      RCLCPP_INFO(lifecycle_node_->get_logger(), "Local costmap created, now configuring...");
      local_costmap_ptr_->configure();
      RCLCPP_INFO(lifecycle_node_->get_logger(), "Local costmap configured successfully");
    } catch (const std::exception& e) {
      RCLCPP_ERROR(lifecycle_node_->get_logger(), "Failed to create/configure local costmap: %s", e.what());
      throw;
    }

    // Activate costmaps
    RCLCPP_INFO(lifecycle_node_->get_logger(), "Activating global costmap...");
    global_costmap_ptr_->activate();
    RCLCPP_INFO(lifecycle_node_->get_logger(), "Global costmap activated");
    
    RCLCPP_INFO(lifecycle_node_->get_logger(), "Activating local costmap...");
    local_costmap_ptr_->activate();
    RCLCPP_INFO(lifecycle_node_->get_logger(), "Local costmap activated");
    
    RCLCPP_INFO(lifecycle_node_->get_logger(), "Costmaps configured and activated");

    // Advertise services
    check_pose_cost_srv_ = node_->template create_service<mbf_msgs::srv::CheckPose>(
        "~/check_pose_cost",
        std::bind(&Nav2NavigationServer::callServiceCheckPoseCost, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    
    check_path_cost_srv_ = node_->template create_service<mbf_msgs::srv::CheckPath>(
        "~/check_path_cost",
        std::bind(&Nav2NavigationServer::callServiceCheckPathCost, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    
    clear_costmaps_srv_ = node_->template create_service<std_srvs::srv::Empty>(
        "~/clear_costmaps",
        std::bind(&Nav2NavigationServer::callServiceClearCostmaps, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

    RCLCPP_INFO(node_->get_logger(), "Nav2 Navigation Server initialized");

    // Initialize all plugins
    initializeServerComponents();
  }

  /**
   * @brief Destructor
   */
  virtual ~Nav2NavigationServer();

  /**
   * @brief Stop the navigation server and deactivate costmaps
   */
  virtual void stop();

  /**
   * @brief Get the global costmap pointer
   * @return Shared pointer to global costmap
   */
  CostmapPtr getGlobalCostmap() { return global_costmap_ptr_; }

  /**
   * @brief Get the local costmap pointer
   * @return Shared pointer to local costmap
   */
  CostmapPtr getLocalCostmap() { return local_costmap_ptr_; }

private:
  //! Create a new planner execution instance
  virtual mbf_abstract_nav::AbstractPlannerExecution::Ptr
  newPlannerExecution(const std::string& plugin_name,
                     const mbf_abstract_core::AbstractPlanner::Ptr plugin_ptr);

  //! Create a new controller execution instance
  virtual mbf_abstract_nav::AbstractControllerExecution::Ptr
  newControllerExecution(const std::string& plugin_name,
                        const mbf_abstract_core::AbstractController::Ptr plugin_ptr);

  //! Create a new recovery execution instance
  virtual mbf_abstract_nav::AbstractRecoveryExecution::Ptr
  newRecoveryExecution(const std::string& plugin_name,
                      const mbf_abstract_core::AbstractRecovery::Ptr plugin_ptr);

  /**
   * @brief Load planner plugin - supports nav2_core, mbf_nav2_core, and mbf_simple_core
   * @param planner_type The type of the planner plugin to load
   * @return Shared pointer to loaded planner, or nullptr if loading failed
   */
  virtual mbf_abstract_core::AbstractPlanner::Ptr loadPlannerPlugin(const std::string& planner_type);

  /**
   * @brief Initialize the planner plugin
   * @param name The name of the planner
   * @param planner_ptr Pointer to the planner object
   * @return true if initialization succeeded, false otherwise
   */
  virtual bool initializePlannerPlugin(const std::string& name,
                                      const mbf_abstract_core::AbstractPlanner::Ptr& planner_ptr);

  /**
   * @brief Load controller plugin - supports nav2_core, mbf_nav2_core, and mbf_simple_core
   * @param controller_type The type of the controller plugin to load
   * @return Shared pointer to loaded controller, or nullptr if loading failed
   */
  virtual mbf_abstract_core::AbstractController::Ptr loadControllerPlugin(const std::string& controller_type);

  /**
   * @brief Initialize the controller plugin
   * @param name The name of the controller
   * @param controller_ptr Pointer to the controller object
   * @return true if initialization succeeded, false otherwise
   */
  virtual bool initializeControllerPlugin(const std::string& name,
                                         const mbf_abstract_core::AbstractController::Ptr& controller_ptr);

  /**
   * @brief Load recovery behavior plugin - supports mbf_nav2_core and mbf_simple_core
   * @param recovery_type The type of the recovery plugin to load
   * @return Shared pointer to loaded recovery behavior, or nullptr if loading failed
   */
  virtual mbf_abstract_core::AbstractRecovery::Ptr loadRecoveryPlugin(const std::string& recovery_type);

  /**
   * @brief Initialize the recovery behavior plugin
   * @param name The name of the recovery behavior
   * @param behavior_ptr Pointer to the recovery behavior object
   * @return true if initialization succeeded, false otherwise
   */
  virtual bool initializeRecoveryPlugin(const std::string& name,
                                       const mbf_abstract_core::AbstractRecovery::Ptr& behavior_ptr);

  /**
   * @brief Service callback to check pose cost
   */
  void callServiceCheckPoseCost(std::shared_ptr<rmw_request_id_t> request_header,
                               std::shared_ptr<mbf_msgs::srv::CheckPose::Request> request,
                               std::shared_ptr<mbf_msgs::srv::CheckPose::Response> response);

  /**
   * @brief Service callback to check path cost
   */
  void callServiceCheckPathCost(std::shared_ptr<rmw_request_id_t> request_header,
                               std::shared_ptr<mbf_msgs::srv::CheckPath::Request> request,
                               std::shared_ptr<mbf_msgs::srv::CheckPath::Response> response);

  /**
   * @brief Service callback to clear costmaps
   */
  void callServiceClearCostmaps(std::shared_ptr<rmw_request_id_t> request_header,
                               std::shared_ptr<std_srvs::srv::Empty::Request> request,
                               std::shared_ptr<std_srvs::srv::Empty::Response> response);

  //! Plugin class loaders for nav2_core plugins
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> nav2_planner_plugin_loader_;
  pluginlib::ClassLoader<nav2_core::Controller> nav2_controller_plugin_loader_;

  //! Plugin class loaders for mbf_nav2_core plugins
  pluginlib::ClassLoader<mbf_nav2_core::Nav2Planner> planner_plugin_loader_;
  pluginlib::ClassLoader<mbf_nav2_core::Nav2Controller> controller_plugin_loader_;
  pluginlib::ClassLoader<mbf_nav2_core::Nav2Recovery> recovery_plugin_loader_;

  //! Plugin class loaders for mbf_simple_core plugins
  pluginlib::ClassLoader<mbf_simple_core::SimplePlanner> simple_planner_plugin_loader_;
  pluginlib::ClassLoader<mbf_simple_core::SimpleController> simple_controller_plugin_loader_;
  pluginlib::ClassLoader<mbf_simple_core::SimpleRecovery> simple_recovery_plugin_loader_;

  //! Shared pointer to the global costmap (used by planners)
  CostmapPtr global_costmap_ptr_;

  //! Shared pointer to the local costmap (used by controllers and recovery behaviors)
  CostmapPtr local_costmap_ptr_;

  //! Flag to enable dedicated threads for costmaps
  bool use_dedicated_thread_;

  //! Lifecycle node for Nav2 plugin compatibility
  rclcpp_lifecycle::LifecycleNode::SharedPtr lifecycle_node_;

  //! Service servers
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr clear_costmaps_srv_;
  rclcpp::Service<mbf_msgs::srv::CheckPose>::SharedPtr check_pose_cost_srv_;
  rclcpp::Service<mbf_msgs::srv::CheckPath>::SharedPtr check_path_cost_srv_;

  //! Mutex for costmap operations
  std::mutex costmap_mutex_;
};

}  // namespace mbf_nav2_nav

#endif  // MBF_NAV2_NAV__NAV2_NAVIGATION_SERVER_H
