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

#ifndef MBF_NAV2_NAV__NAV2_RECOVERY_EXECUTION_H
#define MBF_NAV2_NAV__NAV2_RECOVERY_EXECUTION_H

#include <mbf_abstract_nav/abstract_recovery_execution.h>
#include <mbf_nav2_core/nav2_recovery.h>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <memory>

namespace mbf_nav2_nav
{

typedef std::shared_ptr<nav2_costmap_2d::Costmap2DROS> CostmapPtr;

/**
 * @brief The Nav2RecoveryExecution binds a costmap to the AbstractRecoveryExecution 
 * and uses the mbf_nav2_core::Nav2Recovery class as base plugin interface.
 * This execution class supports both mbf_nav2_core and mbf_simple_core plugins.
 *
 * @ingroup recovery_execution nav2_server
 */
class Nav2RecoveryExecution : public mbf_abstract_nav::AbstractRecoveryExecution
{
public:
  /**
   * @brief Constructor
   * @param name Name of the recovery behavior plugin
   * @param recovery_ptr Pointer to the recovery behavior plugin
   * @param robot_info Pointer to robot information
   * @param costmap_ptr Shared pointer to the costmap (typically local costmap)
   * @param node Shared pointer to the ROS2 node
   */
  Nav2RecoveryExecution(const std::string& name,
                        const mbf_abstract_core::AbstractRecovery::Ptr& recovery_ptr,
                        const mbf_utility::RobotInformation::ConstPtr& robot_info,
                        const CostmapPtr& costmap_ptr,
                        const rclcpp::Node::SharedPtr& node);

  /**
   * @brief Destructor
   */
  virtual ~Nav2RecoveryExecution();

private:
  //! Costmap for recovery behaviors (typically local costmap)
  CostmapPtr costmap_ptr_;
};

}  // namespace mbf_nav2_nav

#endif  // MBF_NAV2_NAV__NAV2_RECOVERY_EXECUTION_H
