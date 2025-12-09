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

#ifndef MBF_NAV2_CORE__NAV2_CONTROLLER_H
#define MBF_NAV2_CORE__NAV2_CONTROLLER_H

#include <mbf_abstract_core/abstract_controller.h>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <string>
#include <vector>
#include <memory>

namespace mbf_nav2_core
{

/**
 * @brief Provides an interface for local controllers used in navigation with Nav2 costmaps.
 * All local controllers written to work with MBF and Nav2 costmaps must adhere to this interface.
 * 
 * @ingroup nav2_controller
 */
class Nav2Controller : public mbf_abstract_core::AbstractController
{
public:
  typedef std::shared_ptr<mbf_nav2_core::Nav2Controller> Ptr;

  /**
   * @brief Given the current position, orientation, and velocity of the robot,
   * compute velocity commands to send to the base.
   * @param pose The current pose of the robot.
   * @param velocity The current velocity of the robot.
   * @param cmd_vel Will be filled with the velocity command to be passed to the robot base.
   * @param message Optional more detailed outcome as a string
   * @return Result code as described on ExePath action result:
   *         SUCCESS           = 0
   *         1..9 are reserved as plugin specific non-error results
   *         FAILURE           = 100  # Unspecified failure, only used for old, non-mbf_core based plugins
   *         CANCELED          = 101
   *         NO_VALID_CMD      = 102
   *         PAT_EXCEEDED      = 103
   *         COLLISION         = 104
   *         OSCILLATION       = 105
   *         ROBOT_STUCK       = 106
   *         MISSED_GOAL       = 107
   *         MISSED_PATH       = 108
   *         BLOCKED_PATH      = 109
   *         INVALID_PATH      = 110
   *         TF_ERROR          = 111
   *         NOT_INITIALIZED   = 112
   *         INVALID_PLUGIN    = 113
   *         INTERNAL_ERROR    = 114
   *         OUT_OF_MAP        = 115
   *         MAP_ERROR         = 116
   *         STOPPED           = 117
   *         121..149 are reserved as plugin specific errors
   */
  virtual uint32_t computeVelocityCommands(const geometry_msgs::msg::PoseStamped& pose,
                                           const geometry_msgs::msg::TwistStamped& velocity,
                                           geometry_msgs::msg::TwistStamped& cmd_vel,
                                           std::string& message) = 0;

  /**
   * @brief Check if the goal pose has been achieved by the local controller
   * @param angle_tolerance The angle tolerance in which the current pose will be partly accepted as reached goal
   * @param dist_tolerance The distance tolerance in which the current pose will be partly accepted as reached goal
   * @return True if achieved, false otherwise
   */
  virtual bool isGoalReached(double dist_tolerance, double angle_tolerance) = 0;

  /**
   * @brief Set the plan that the local controller is following
   * @param plan The plan to pass to the local controller
   * @return True if the plan was updated successfully, false otherwise
   */
  virtual bool setPlan(const std::vector<geometry_msgs::msg::PoseStamped>& plan) = 0;

  /**
   * @brief Requests the controller to cancel, e.g. if it takes too much time.
   * @return True if a cancel has been successfully requested, false if not implemented.
   */
  virtual bool cancel() = 0;

  /**
   * @brief Initializes the controller plugin with a user configured name and pointers to costmap and tf
   * @param name The user configured name, which is used as namespace for parameters, etc.
   * @param tf_ptr A shared pointer to a transform buffer
   * @param costmap_ptr A shared pointer to the costmap instance to access for local planning
   * @param node A shared pointer to the ROS2 node
   * @return true if initialization was successful, false otherwise
   */
  virtual bool initialize(const std::string& name,
                         const std::shared_ptr<tf2_ros::Buffer>& tf_ptr,
                         const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>& costmap_ptr,
                         const rclcpp::Node::SharedPtr& node) = 0;

  /**
   * @brief Virtual destructor for the interface
   */
  virtual ~Nav2Controller() {}

protected:
  Nav2Controller() {}
};

}  // namespace mbf_nav2_core

#endif  // MBF_NAV2_CORE__NAV2_CONTROLLER_H
