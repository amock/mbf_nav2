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

#ifndef MBF_NAV2_CORE__NAV2_RECOVERY_H
#define MBF_NAV2_CORE__NAV2_RECOVERY_H

#include <mbf_abstract_core/abstract_recovery.h>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <string>
#include <memory>

namespace mbf_nav2_core
{

/**
 * @brief Provides an interface for recovery behaviors used in navigation with Nav2 costmaps.
 * All recovery behaviors written to work with MBF and Nav2 costmaps must adhere to this interface.
 * 
 * @ingroup nav2_recovery
 */
class Nav2Recovery : public mbf_abstract_core::AbstractRecovery
{
public:
  typedef std::shared_ptr<mbf_nav2_core::Nav2Recovery> Ptr;

  /**
   * @brief Runs the recovery behavior
   * @param message Optional more detailed outcome as a string
   * @return Result code as described on Recovery action result:
   *         SUCCESS         = 0
   *         1..9 are reserved as plugin specific non-error results
   *         FAILURE         = 150  # Unspecified failure, only used for old, non-mbf_core based plugins
   *         CANCELED        = 151
   *         PAT_EXCEEDED    = 152
   *         TF_ERROR        = 153
   *         NOT_INITIALIZED = 154
   *         INVALID_PLUGIN  = 155
   *         INTERNAL_ERROR  = 156
   *         171..199 are reserved as plugin specific errors
   */
  virtual uint32_t runBehavior(std::string& message) = 0;

  /**
   * @brief Requests the recovery behavior to cancel
   * @return True if a cancel has been successfully requested, false if not implemented.
   */
  virtual bool cancel() = 0;

  /**
   * @brief Initializes the recovery behavior plugin with a user configured name and pointers to costmap and tf
   * @param name The user configured name, which is used as namespace for parameters, etc.
   * @param tf_ptr A shared pointer to a transform buffer
   * @param costmap_ptr A shared pointer to the costmap instance (typically local costmap)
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
  virtual ~Nav2Recovery() {}

protected:
  Nav2Recovery() {}
};

}  // namespace mbf_nav2_core

#endif  // MBF_NAV2_CORE__NAV2_RECOVERY_H
