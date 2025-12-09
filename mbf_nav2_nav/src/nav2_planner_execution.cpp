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

#include "mbf_nav2_nav/nav2_planner_execution.h"
#include <rclcpp/logging.hpp>

namespace mbf_nav2_nav
{

Nav2PlannerExecution::Nav2PlannerExecution(const std::string& name,
                                           const mbf_abstract_core::AbstractPlanner::Ptr& planner_ptr,
                                           const mbf_utility::RobotInformation::ConstPtr& robot_info,
                                           const CostmapPtr& costmap_ptr,
                                           const rclcpp::Node::SharedPtr& node)
  : AbstractPlannerExecution(name, planner_ptr, robot_info, node)
  , costmap_ptr_(costmap_ptr)
{
  lock_costmap_ = node_->declare_parameter("planner_lock_costmap", true);
}

Nav2PlannerExecution::~Nav2PlannerExecution()
{
}

uint32_t Nav2PlannerExecution::makePlan(const geometry_msgs::msg::PoseStamped& start,
                                        const geometry_msgs::msg::PoseStamped& goal,
                                        double tolerance,
                                        std::vector<geometry_msgs::msg::PoseStamped>& plan,
                                        double& cost,
                                        std::string& message)
{
  rclcpp::Time start_time = node_->now();
  
  // Lock the costmap while planning if configured to do so
  // This ensures thread-safe access when costmap is being updated
  if (lock_costmap_ && costmap_ptr_)
  {
    // Lock costmap mutex during planning
    auto costmap = costmap_ptr_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
    uint32_t outcome = planner_->makePlan(start, goal, tolerance, plan, cost, message);
    RCLCPP_INFO_STREAM(node_->get_logger(), 
                      "Runtime of " << plugin_name_ << ": " 
                      << (node_->now() - start_time).nanoseconds() * 1e-6 << " ms");
    return outcome;
  }
  
  // Call planner without locking
  uint32_t outcome = planner_->makePlan(start, goal, tolerance, plan, cost, message);
  RCLCPP_INFO_STREAM(node_->get_logger(), 
                    "Runtime of " << plugin_name_ << ": " 
                    << (node_->now() - start_time).nanoseconds() * 1e-6 << " ms");
  return outcome;
}

}  // namespace mbf_nav2_nav
