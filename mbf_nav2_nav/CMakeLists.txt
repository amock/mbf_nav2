cmake_minimum_required(VERSION 3.5)
project(mbf_nav2_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# DEFAULT RELEASE
if (NOT EXISTS ${CMAKE_BINARY_DIR}/CMakeCache.txt)
  if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "" FORCE)
  endif()
endif()

find_package(ament_cmake_ros REQUIRED)

# ROS dependencies
set(dependencies
  geometry_msgs
  mbf_abstract_nav
  mbf_simple_core
  mbf_nav2_core
  mbf_msgs
  mbf_utility
  nav_msgs
  nav2_costmap_2d
  nav2_core
  nav2_util
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_srvs
  tf2_ros
)

foreach(dep IN LISTS dependencies)
  find_package(${dep} REQUIRED)
endforeach()

include_directories(
  include
)

# Create navigation server library
add_library(mbf_nav2_server
  src/nav2_controller_execution.cpp
  src/nav2_navigation_server.cpp
  src/nav2_planner_execution.cpp
  src/nav2_recovery_execution.cpp
)

target_include_directories(mbf_nav2_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(mbf_nav2_server ${dependencies})

# Create executable
add_executable(${PROJECT_NAME} src/mbf_nav2_nav.cpp)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME} ${dependencies})

target_link_libraries(${PROJECT_NAME}
  mbf_nav2_server
)

# Install
install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS mbf_nav2_server
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(mbf_nav2_server)
ament_export_dependencies(${dependencies})

ament_package()
