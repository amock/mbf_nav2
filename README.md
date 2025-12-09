# MBF Nav2 Integration

This package provides integration between Move Base Flex (MBF) and Nav2's costmap-based navigation system for ROS 2.

## Packages

### mbf_nav2_core

Plugin interfaces for MBF to work with Nav2 costmaps:

- **Nav2Planner**: Base class for global planners using Nav2 costmaps
- **Nav2Controller**: Base class for local controllers using Nav2 costmaps  
- **Nav2Recovery**: Base class for recovery behaviors using Nav2 costmaps

All interfaces inherit from `mbf_abstract_core` and accept `std::shared_ptr<nav2_costmap_2d::Costmap2DROS>` in their initialize methods.

### mbf_nav2_nav

Navigation server implementation with execution wrappers:

- **Nav2NavigationServer**: Main server managing costmaps and plugin loading
- **Nav2PlannerExecution**: Execution wrapper for planner plugins with optional costmap locking
- **Nav2ControllerExecution**: Execution wrapper for controller plugins with optional costmap locking
- **Nav2RecoveryExecution**: Execution wrapper for recovery behavior plugins

## Features

### Multi-Plugin Support

The server supports three types of plugins with automatic detection:

1. **nav2_core plugins** - Direct Nav2 plugins (`nav2_core::GlobalPlanner`, `nav2_core::Controller`)
2. **mbf_nav2_core plugins** - MBF plugins with Nav2 costmap support
3. **mbf_simple_core plugins** - Simple MBF plugins without costmap dependency

Plugins are loaded in priority order: nav2_core → mbf_nav2_core → mbf_simple_core

### Dual Costmap Architecture

- **Global Costmap**: Used by planner plugins (configured under `global_costmap.*` parameters)
- **Local Costmap**: Used by controller and recovery plugins (configured under `local_costmap.*` parameters)

Both costmaps are managed with full lifecycle support (configure, activate, deactivate, cleanup).

### Thread-Safe Costmap Access

Optional costmap locking during plugin calls via parameters:
- `planner_lock_costmap` (default: true) - Locks global costmap during planning
- `controller_lock_costmap` (default: true) - Locks local costmap during control

### Parameter Configuration

All parameters follow MBF's namespace structure:

```yaml
mbf_nav2_nav:
  # Costmap configurations (Nav2 hierarchy)
  global_costmap:
    update_frequency: 1.0
    publish_frequency: 1.0
    global_frame: map
    robot_base_frame: base_link
    plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
    # ... costmap plugin configurations
    
  local_costmap:
    update_frequency: 5.0
    publish_frequency: 2.0
    global_frame: odom
    robot_base_frame: base_link
    plugins: ["obstacle_layer", "inflation_layer"]
    # ... costmap plugin configurations
  
  # MBF planner/controller configurations
  planners:
    - name: NavfnPlanner
      type: nav2_navfn_planner/NavfnPlanner  # nav2_core plugin
    - name: MyCustomPlanner
      type: my_package/MyNav2Planner  # mbf_nav2_core plugin
      
  controllers:
    - name: DWBController
      type: nav2_dwb_controller/DWBLocalPlanner  # nav2_core plugin
    - name: MyCustomController
      type: my_package/MyNav2Controller  # mbf_nav2_core plugin
```

## Building

```bash
cd ~/mesh_nav_ws
colcon build --packages-select mbf_nav2_core mbf_nav2_nav
```

## Running

```bash
ros2 run mbf_nav2_nav mbf_nav2_nav --ros-args --params-file config.yaml
```

## Creating Custom Plugins

### MBF Nav2 Core Plugin Example

```cpp
#include <mbf_nav2_core/nav2_planner.h>

class MyNav2Planner : public mbf_nav2_core::Nav2Planner
{
public:
  bool initialize(const std::string& name,
                 const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>& costmap_ptr,
                 const rclcpp::Node::SharedPtr& node) override
  {
    costmap_ = costmap_ptr;
    // ... initialization
    return true;
  }
  
  uint32_t makePlan(const geometry_msgs::msg::PoseStamped& start,
                   const geometry_msgs::msg::PoseStamped& goal,
                   double tolerance,
                   std::vector<geometry_msgs::msg::PoseStamped>& plan,
                   double& cost,
                   std::string& message) override
  {
    // Use costmap_->getCostmap() for planning
    // Return MBF result codes
  }
  
  bool cancel() override { return false; }
  
private:
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
};

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(MyNav2Planner, mbf_nav2_core::Nav2Planner)
```

## Services

- `~/check_pose_cost` - Check cost of a pose in costmap
- `~/check_path_cost` - Check cost of a path in costmap
- `~/clear_costmaps` - Clear both global and local costmaps

## Architecture Notes

- Follows the same structure as `mbf_mesh_nav` but with Nav2 costmaps instead of mesh maps
- Direct support for existing Nav2 plugins without wrappers or adapters
- Compatible with standard MBF action interfaces (GetPath, ExePath, Recovery, MoveBase)
- Lifecycle management for Nav2 plugins (configure/activate/deactivate/cleanup)

## Dependencies

- `mbf_abstract_core`, `mbf_abstract_nav` - MBF base classes
- `mbf_simple_core` - Simple plugin support
- `nav2_costmap_2d`, `nav2_core` - Nav2 costmap and plugin interfaces
- `pluginlib` - Plugin loading
- `tf2_ros` - Transform support
