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

#ifndef MBF_NAV2_NAV__NAV2_CONTROLLER_EXECUTION_H
#define MBF_NAV2_NAV__NAV2_CONTROLLER_EXECUTION_H

#include <mbf_abstract_nav/abstract_controller_execution.h>
#include <mbf_nav2_core/nav2_controller.h>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <memory>

namespace mbf_nav2_nav
{

typedef std::shared_ptr<nav2_costmap_2d::Costmap2DROS> CostmapPtr;

/**
 * @brief The Nav2ControllerExecution binds a costmap to the AbstractControllerExecution 
 * and uses the mbf_nav2_core::Nav2Controller class as base plugin interface.
 * This execution class supports both mbf_nav2_core and mbf_simple_core plugins.
 *
 * @ingroup controller_execution nav2_server
 */
class Nav2ControllerExecution : public mbf_abstract_nav::AbstractControllerExecution
{
public:
  /**
   * @brief Constructor
   * @param name Name of the controller plugin
   * @param controller_ptr Pointer to the controller plugin
   * @param robot_info Pointer to robot information
   * @param vel_pub Publisher for velocity commands
   * @param goal_pub Publisher for current goal
   * @param costmap_ptr Shared pointer to the costmap
   * @param node Shared pointer to the ROS2 node
   */
  Nav2ControllerExecution(const std::string& name,
                          const mbf_abstract_core::AbstractController::Ptr& controller_ptr,
                          const mbf_utility::RobotInformation::ConstPtr& robot_info,
                          const rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr& vel_pub,
                          const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr& goal_pub,
                          const CostmapPtr& costmap_ptr,
                          const rclcpp::Node::SharedPtr& node);

  /**
   * @brief Destructor
   */
  virtual ~Nav2ControllerExecution();

protected:
  /**
   * @brief Request plugin for a new velocity command. We override this method to 
   * optionally lock the costmap before calling the controller.
   * @param robot_pose The current pose of the robot
   * @param robot_velocity The current velocity of the robot
   * @param cmd_vel The computed velocity command
   * @param message Detailed outcome message
   * @return Result code as described in ExePath action result
   */
  virtual uint32_t computeVelocityCmd(const geometry_msgs::msg::PoseStamped& robot_pose,
                                     const geometry_msgs::msg::TwistStamped& robot_velocity,
                                     geometry_msgs::msg::TwistStamped& cmd_vel,
                                     std::string& message);

private:
  //! Costmap for navigation control
  CostmapPtr costmap_ptr_;

  //! Whether to lock costmap before calling the controller
  bool lock_costmap_;
};

}  // namespace mbf_nav2_nav

#endif  // MBF_NAV2_NAV__NAV2_CONTROLLER_EXECUTION_H
