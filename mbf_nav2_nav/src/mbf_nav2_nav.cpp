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

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

#include "mbf_nav2_nav/nav2_navigation_server.h"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  
  std::cout << "Creating LifecycleNode..." << std::endl;
  
  // Use LifecycleNode for Nav2 plugin compatibility
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("mbf_nav2_nav");
  
  RCLCPP_INFO(node->get_logger(), "Starting MBF Nav2 Navigation Server");
  std::cout << "LifecycleNode created, creating TF buffer..." << std::endl;

  // Create TF buffer and listener
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  std::cout << "TF buffer created, creating TF listener..." << std::endl;
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
  std::cout << "TF listener created, creating navigation server..." << std::endl;

  // Create navigation server
  mbf_nav2_nav::Nav2NavigationServer nav_server(tf_buffer, node);
  std::cout << "Navigation server created successfully" << std::endl;

  // Spin - add only the main node's base interface
  // Note: Costmaps run on their own dedicated threads, so they don't need to be added here
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  
  RCLCPP_INFO(node->get_logger(), "MBF Nav2 Navigation Server is ready");
  
  executor.spin();

  RCLCPP_INFO(node->get_logger(), "Shutting down MBF Nav2 Navigation Server");
  
  rclcpp::shutdown();
  return 0;
}
