# Nav2 Detection ROSject

A complete ROS2 Humble + Nav2 + Gazebo package integrating custom object detection (YOLOv8) with autonomous navigation. Supports single and multi-robot configurations, multiple SLAM backends, and various simulation environments.

---

## Table of Contents

1. [Overview](#overview)
2. [Quick Start](#quick-start)
3. [Architecture](#architecture)
4. [Installation](#installation)
5. [Running the System](#running-the-system)
6. [Configuration Guide](#configuration-guide)
7. [Switching SLAM Backends](#switching-slam-backends)
8. [Multi-Robot Setup](#multi-robot-setup)
9. [Custom Environments](#custom-environments)
10. [Integration Options](#integration-options)
11. [Troubleshooting](#troubleshooting)
12. [API Reference](#api-reference)

---

## Overview

This ROSject provides a complete autonomous mobile robot system that can:

- **Detect objects** using custom-trained YOLOv8 models
- **Navigate autonomously** using Nav2 with multiple planner options
- **Build maps** using various SLAM backends (SLAM Toolbox, Cartographer, RTABMap)
- **Coordinate multiple robots** with namespace isolation
- **Simulate** in Gazebo with warehouse, office, or custom environments

### Key Features

| Feature | Description |
|---------|-------------|
| Object Detection | YOLOv8 integration with 3D pose estimation |
| Path Planning | A*, NavFn, Smac Planner (Hybrid-A*, State Lattice) |
| SLAM Options | SLAM Toolbox, Cartographer, RTABMap |
| Multi-Robot | Up to 10 robots with collision avoidance |
| Environments | Warehouse, office, outdoor, custom |
| Hardware Ready | Tested on TurtleBot3, Jackal, custom robots |

### System Requirements

- Ubuntu 22.04
- ROS2 Humble
- Gazebo Classic 11 or Ignition Fortress
- NVIDIA GPU (recommended for detection)
- 8GB+ RAM

---

## Quick Start

```bash
# 1. Clone and build
cd ~/ros2_ws/src
git clone <this-repo> nav2_detector
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select nav2_detector
source install/setup.bash

# 2. Launch single robot with detection
ros2 launch nav2_detector single_robot.launch.py

# 3. In another terminal - send navigation goal
ros2 run nav2_detector send_goal.py --x 2.0 --y 1.0

# 4. View detections
ros2 topic echo /detections
```

---

## Architecture

```
┌─────────────────────────────────────────────────────────────────────────┐
│                           NAV2 DETECTION SYSTEM                         │
├─────────────────────────────────────────────────────────────────────────┤
│                                                                         │
│  ┌──────────────┐    ┌──────────────┐    ┌──────────────────────────┐  │
│  │   Gazebo     │───▶│   Sensors    │───▶│     Perception Layer     │  │
│  │  Simulation  │    │  RGB-D/LiDAR │    │  ┌────────┐ ┌─────────┐  │  │
│  └──────────────┘    └──────────────┘    │  │ YOLOv8 │ │  SLAM   │  │  │
│                                          │  │Detector│ │ Backend │  │  │
│                                          │  └────┬───┘ └────┬────┘  │  │
│                                          └───────┼──────────┼───────┘  │
│                                                  │          │          │
│                                                  ▼          ▼          │
│  ┌──────────────────────────────────────────────────────────────────┐  │
│  │                      Navigation Stack (Nav2)                      │  │
│  │  ┌─────────────┐  ┌─────────────┐  ┌─────────────┐              │  │
│  │  │   Planner   │  │ Controller  │  │  Recovery   │              │  │
│  │  │   Server    │  │   Server    │  │  Behaviors  │              │  │
│  │  │ (A*/Smac)   │  │  (DWB/TEB)  │  │(Spin/Backup)│              │  │
│  │  └──────┬──────┘  └──────┬──────┘  └─────────────┘              │  │
│  │         │                │                                       │  │
│  │         ▼                ▼                                       │  │
│  │  ┌─────────────────────────────────────────────────────────────┐│  │
│  │  │                    Costmap 2D                                ││  │
│  │  │   [Static] + [Obstacle] + [Inflation] + [Detection Layer]   ││  │
│  │  └─────────────────────────────────────────────────────────────┘│  │
│  └──────────────────────────────────────────────────────────────────┘  │
│                                    │                                    │
│                                    ▼                                    │
│  ┌──────────────────────────────────────────────────────────────────┐  │
│  │                     Behavior Coordination                         │  │
│  │     ┌───────────────────────────────────────────────────────┐    │  │
│  │     │  Detection-Based Controller (Pick & Place Pipeline)   │    │  │
│  │     │  [IDLE] → [DETECT] → [APPROACH] → [PICK] → [PLACE]   │    │  │
│  │     └───────────────────────────────────────────────────────┘    │  │
│  └──────────────────────────────────────────────────────────────────┘  │
│                                    │                                    │
│                                    ▼                                    │
│                            ┌──────────────┐                            │
│                            │   /cmd_vel   │                            │
│                            │   (Twist)    │                            │
│                            └──────────────┘                            │
└─────────────────────────────────────────────────────────────────────────┘
```

### Package Structure

```
nav2_detector/
├── config/
│   ├── nav2_params.yaml           # Nav2 configuration
│   ├── slam_toolbox_params.yaml   # SLAM Toolbox config
│   ├── cartographer.lua           # Cartographer config
│   ├── detector_params.yaml       # YOLOv8 detector config
│   └── multi_robot_params.yaml    # Multi-robot config
├── launch/
│   ├── single_robot.launch.py     # Single robot + Nav2 + Detection
│   ├── multi_robot.launch.py      # Multiple robots
│   ├── slam.launch.py             # SLAM only
│   ├── navigation.launch.py       # Navigation with existing map
│   └── simulation.launch.py       # Gazebo world only
├── maps/
│   ├── warehouse.yaml             # Pre-built warehouse map
│   └── office.yaml                # Pre-built office map
├── worlds/
│   ├── warehouse.sdf              # Warehouse environment
│   ├── office.sdf                 # Office environment
│   └── outdoor.sdf                # Outdoor environment
├── urdf/
│   ├── detection_robot.urdf.xacro # Main robot description
│   └── sensors/                   # Sensor macros
├── nav2_detector/
│   ├── detector_node.py           # YOLOv8 detection
│   ├── nav2_client.py             # Navigation client
│   ├── detection_costmap_layer.py # Custom costmap layer
│   └── coordinator.py             # Multi-robot coordinator
├── scripts/
│   ├── train_model.py             # Model training pipeline
│   └── send_goal.py               # CLI goal sender
├── rviz/
│   └── nav2_detection.rviz        # RViz configuration
└── README.md
```

---

## Installation

### Prerequisites

```bash
# ROS2 Humble (if not installed)
sudo apt update && sudo apt install -y ros-humble-desktop

# Nav2
sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup

# SLAM backends
sudo apt install -y ros-humble-slam-toolbox
sudo apt install -y ros-humble-cartographer-ros  # Optional
sudo apt install -y ros-humble-rtabmap-ros       # Optional

# Gazebo
sudo apt install -y ros-humble-gazebo-ros-pkgs

# Python dependencies
pip3 install ultralytics opencv-python-headless numpy torch --break-system-packages
```

### Build Package

```bash
cd ~/ros2_ws/src
git clone <this-repo> nav2_detector

cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select nav2_detector --symlink-install
source install/setup.bash
```

### Download Pre-trained Model (Optional)

```bash
# Use provided script to download warehouse detection model
ros2 run nav2_detector download_model.py --model warehouse_v1
```

---

## Running the System

### Launch Options

#### 1. Single Robot with Full Stack

```bash
# Complete system: Gazebo + Robot + SLAM + Nav2 + Detection
ros2 launch nav2_detector single_robot.launch.py

# With specific options
ros2 launch nav2_detector single_robot.launch.py \
    world:=warehouse \
    slam:=true \
    use_detection:=true \
    model_path:=models/best.pt
```

#### 2. Navigation with Pre-built Map

```bash
# Use existing map (no SLAM)
ros2 launch nav2_detector navigation.launch.py \
    map:=maps/warehouse.yaml \
    use_sim_time:=true
```

#### 3. SLAM Only (Map Building)

```bash
# Build map with teleoperation
ros2 launch nav2_detector slam.launch.py slam_backend:=slam_toolbox

# In another terminal - teleoperate
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Save map when done
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map
```

#### 4. Multi-Robot System

```bash
# Launch 3 robots
ros2 launch nav2_detector multi_robot.launch.py num_robots:=3

# Send goals to specific robot
ros2 run nav2_detector send_goal.py --robot robot1 --x 2.0 --y 1.0
ros2 run nav2_detector send_goal.py --robot robot2 --x -2.0 --y 1.0
```

### Interacting with the System

```bash
# Send navigation goal
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 1.0}}}}"

# View detections
ros2 topic echo /detections

# View detection image
ros2 run rqt_image_view rqt_image_view /detections/annotated_image

# Monitor navigation status
ros2 topic echo /navigate_to_pose/_action/status
```

---

## Configuration Guide

### Nav2 Parameters (`config/nav2_params.yaml`)

```yaml
# Planner configuration
planner_server:
  ros__parameters:
    expected_planner_frequency: 20.0
    planner_plugins: ["GridBased"]
    
    GridBased:
      plugin: "nav2_navfn_planner/NavfnPlanner"
      tolerance: 0.5
      use_astar: true           # true = A*, false = Dijkstra
      allow_unknown: true

# Controller configuration  
controller_server:
  ros__parameters:
    controller_frequency: 20.0
    controller_plugins: ["FollowPath"]
    
    FollowPath:
      plugin: "dwb_core::DWBLocalPlanner"
      min_vel_x: 0.0
      max_vel_x: 0.5
      max_vel_theta: 1.0
      min_speed_xy: 0.0
      max_speed_xy: 0.5
      acc_lim_x: 2.5
      acc_lim_theta: 3.2
      decel_lim_x: -2.5
      
# Recovery behaviors
recoveries_server:
  ros__parameters:
    recovery_plugins: ["spin", "backup", "wait"]
    spin:
      plugin: "nav2_recoveries/Spin"
    backup:
      plugin: "nav2_recoveries/BackUp"
    wait:
      plugin: "nav2_recoveries/Wait"
```

### Detector Parameters (`config/detector_params.yaml`)

```yaml
detector_node:
  ros__parameters:
    model_path: "models/best.pt"
    confidence_threshold: 0.5
    iou_threshold: 0.45
    device: "cuda:0"                    # "cpu" for CPU-only
    image_topic: "/camera/color/image_raw"
    depth_topic: "/camera/depth/image_raw"
    publish_3d_poses: true
    target_fps: 15.0
```

---

## Switching SLAM Backends

This package supports three SLAM backends. Choose based on your requirements:

### Comparison Table

| Feature | SLAM Toolbox | Cartographer | RTABMap |
|---------|--------------|--------------|---------|
| Sensor | 2D LiDAR | 2D/3D LiDAR | RGB-D/Stereo/LiDAR |
| Loop Closure | Yes | Yes | Yes (visual) |
| 3D Mapping | No | Yes (with 3D LiDAR) | Yes |
| CPU Usage | Low | Medium | High |
| Best For | Simple 2D mapping | Large-scale 2D/3D | Visual SLAM, RGB-D |

### SLAM Toolbox (Default)

Best for most 2D mapping scenarios. Low resource usage, good loop closure.

```bash
ros2 launch nav2_detector slam.launch.py slam_backend:=slam_toolbox
```

**Configuration** (`config/slam_toolbox_params.yaml`):
```yaml
slam_toolbox:
  ros__parameters:
    solver_plugin: solver_plugins::CeresSolver
    ceres_linear_solver: SPARSE_NORMAL_CHOLESKY
    ceres_preconditioner: SCHUR_JACOBI
    ceres_trust_strategy: LEVENBERG_MARQUARDT
    ceres_dogleg_type: TRADITIONAL_DOGLEG
    
    # Matching parameters
    correlation_search_space_dimension: 0.5
    correlation_search_space_resolution: 0.01
    correlation_search_space_smear_deviation: 0.1
    
    # Loop closure
    do_loop_closing: true
    loop_match_minimum_chain_size: 10
    loop_match_maximum_variance_coarse: 3.0
    
    # Map update
    map_update_interval: 5.0
    resolution: 0.05
    
    # Scan matching
    use_scan_matching: true
    use_scan_barycenter: true
    minimum_travel_distance: 0.5
    minimum_travel_heading: 0.5
    
    mode: mapping  # or "localization" for existing map
```

### Cartographer

Best for large-scale mapping and when you need submaps.

```bash
ros2 launch nav2_detector slam.launch.py slam_backend:=cartographer
```

**Configuration** (`config/cartographer.lua`):
```lua
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

-- 2D SLAM configuration
TRAJECTORY_BUILDER_2D.min_range = 0.1
TRAJECTORY_BUILDER_2D.max_range = 12.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.0
TRAJECTORY_BUILDER_2D.use_imu_data = false
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 4

POSE_GRAPH.optimize_every_n_nodes = 90
POSE_GRAPH.constraint_builder.min_score = 0.65

return options
```

### RTABMap (Visual SLAM)

Best when using RGB-D cameras for both mapping and detection.

```bash
ros2 launch nav2_detector slam.launch.py slam_backend:=rtabmap
```

**Configuration** (`config/rtabmap_params.yaml`):
```yaml
rtabmap:
  ros__parameters:
    frame_id: "base_link"
    odom_frame_id: "odom"
    map_frame_id: "map"
    subscribe_depth: true
    subscribe_rgb: true
    subscribe_scan: true
    approx_sync: true
    
    # RTAB-Map parameters
    Mem/IncrementalMemory: "true"
    Mem/InitWMWithAllNodes: "false"
    
    # Loop closure
    Rtabmap/DetectionRate: "1"
    RGBD/NeighborLinkRefining: "true"
    RGBD/ProximityBySpace: "true"
    RGBD/AngularUpdate: "0.1"
    RGBD/LinearUpdate: "0.1"
    
    # Visual features
    Vis/MinInliers: "15"
    Vis/InlierDistance: "0.1"
    
    # Grid map
    Grid/FromDepth: "true"
    Grid/MaxGroundHeight: "0.05"
    Grid/MaxObstacleHeight: "2.0"
```

### Switching at Runtime

```bash
# Stop current SLAM
ros2 lifecycle set /slam_toolbox shutdown

# Start different backend
ros2 launch nav2_detector slam.launch.py slam_backend:=cartographer
```

---

## Multi-Robot Setup

### Architecture

```
                    ┌─────────────────────────────────┐
                    │         Coordinator Node         │
                    │   (Task allocation, conflict    │
                    │    resolution, fleet mgmt)      │
                    └───────────────┬─────────────────┘
                                    │
           ┌────────────────────────┼────────────────────────┐
           │                        │                        │
           ▼                        ▼                        ▼
    ┌─────────────┐          ┌─────────────┐          ┌─────────────┐
    │   robot1/   │          │   robot2/   │          │   robot3/   │
    │  namespace  │          │  namespace  │          │  namespace  │
    ├─────────────┤          ├─────────────┤          ├─────────────┤
    │ - Nav2      │          │ - Nav2      │          │ - Nav2      │
    │ - Detector  │          │ - Detector  │          │ - Detector  │
    │ - AMCL      │          │ - AMCL      │          │ - AMCL      │
    └─────────────┘          └─────────────┘          └─────────────┘
```

### Launch Multi-Robot System

```bash
# Launch 3 robots in warehouse
ros2 launch nav2_detector multi_robot.launch.py \
    num_robots:=3 \
    world:=warehouse \
    use_detection:=true
```

### Configuration (`config/multi_robot_params.yaml`)

```yaml
# Robot spawn positions
robot_spawns:
  robot1:
    x: 0.0
    y: 0.0
    yaw: 0.0
  robot2:
    x: -2.0
    y: 0.0
    yaw: 0.0
  robot3:
    x: 0.0
    y: -2.0
    yaw: 1.57

# Coordinator settings
coordinator:
  ros__parameters:
    update_rate: 10.0
    collision_radius: 0.5
    priority_mode: "distance"  # or "fifo", "task_priority"
    
# Per-robot Nav2 modifications
robot_nav2_params:
  # Reduce speeds to avoid collisions
  max_vel_x: 0.3
  max_vel_theta: 0.8
  
  # Increase inflation for safety
  inflation_radius: 0.7
```

### Interacting with Multiple Robots

```bash
# Send goals to specific robots
ros2 action send_goal /robot1/navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 1.0}}}}"

ros2 action send_goal /robot2/navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: 'map'}, pose: {position: {x: -2.0, y: 1.0}}}}"

# View all robot positions
ros2 topic echo /tf

# Coordinate task assignment
ros2 service call /coordinator/assign_task nav2_detector/srv/AssignTask \
    "{robot_id: 'robot1', target_x: 3.0, target_y: 2.0, task_type: 'pickup'}"
```

### Multi-Robot Costmap Layer

The package includes a custom costmap layer that adds other robots as obstacles:

```yaml
# In nav2_params.yaml for each robot
local_costmap:
  local_costmap:
    ros__parameters:
      plugins: ["obstacle_layer", "other_robots_layer", "inflation_layer"]
      
      other_robots_layer:
        plugin: "nav2_detector/OtherRobotsLayer"
        enabled: true
        robot_radius: 0.3
        tf_prefix: "robot"
        num_robots: 3
        current_robot: "robot1"
```

---

## Custom Environments

### Using Built-in Environments

```bash
# Warehouse (default)
ros2 launch nav2_detector single_robot.launch.py world:=warehouse

# Office
ros2 launch nav2_detector single_robot.launch.py world:=office

# Outdoor
ros2 launch nav2_detector single_robot.launch.py world:=outdoor
```

### Creating Custom Environments

#### 1. Create World File

```xml
<!-- worlds/my_custom_world.sdf -->
<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="my_custom_world">
    
    <!-- Physics -->
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
    </physics>
    
    <!-- Lighting -->
    <include>
      <uri>model://sun</uri>
    </include>
    
    <!-- Ground -->
    <include>
      <uri>model://ground_plane</uri>
    </include>
    
    <!-- Your custom models here -->
    <model name="wall_1">
      <static>true</static>
      <pose>5 0 1 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry>
            <box><size>0.2 10 2</size></box>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <box><size>0.2 10 2</size></box>
          </geometry>
        </visual>
      </link>
    </model>
    
    <!-- Add objects for detection -->
    <include>
      <uri>model://cardboard_box</uri>
      <pose>2 1 0.15 0 0 0</pose>
    </include>
    
  </world>
</sdf>
```

#### 2. Add to Launch

```bash
ros2 launch nav2_detector single_robot.launch.py \
    world_file:=/path/to/my_custom_world.sdf
```

#### 3. Generate Map from Custom World

```bash
# Launch SLAM
ros2 launch nav2_detector slam.launch.py \
    world_file:=/path/to/my_custom_world.sdf

# Teleoperate to map
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Save map
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_custom_map
```

### Importing from External Sources

#### From Blender/CAD

```bash
# Export as COLLADA (.dae) from Blender
# Then create Gazebo model structure:

mkdir -p ~/.gazebo/models/my_building/meshes
cp my_building.dae ~/.gazebo/models/my_building/meshes/

# Create model.config and model.sdf
```

#### From Floor Plans

```bash
# Use pgm_map_creator or similar tool
ros2 run nav2_map_server map_saver_cli -f my_map

# Edit the resulting .yaml and .pgm files
```

---

## Integration Options

This package is designed to integrate with other systems. Here are common integration patterns:

### 1. MoveIt2 (Manipulation)

For adding robot arm manipulation:

```python
# In your integration node
from moveit_msgs.action import MoveGroup
from nav2_detector.msg import DetectedObject

class ManipulationIntegration(Node):
    def detection_callback(self, msg: DetectedObject):
        # Navigate to object
        await self.navigate_to(msg.pose)
        
        # Plan arm motion
        await self.moveit_plan_to(msg.grasp_pose)
        
        # Execute grasp
        await self.execute_grasp()
```

Add to your launch:
```python
# Add MoveIt2 launch
IncludeLaunchDescription(
    PythonLaunchDescriptionSource([
        FindPackageShare('my_robot_moveit'), '/launch/move_group.launch.py'
    ])
)
```

### 2. ROS2 Control (Hardware)

For real hardware deployment:

```yaml
# config/ros2_control.yaml
controller_manager:
  ros__parameters:
    update_rate: 100

    diff_drive_controller:
      type: diff_drive_controller/DiffDriveController

    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster

diff_drive_controller:
  ros__parameters:
    left_wheel_names: ["left_wheel_joint"]
    right_wheel_names: ["right_wheel_joint"]
    wheel_separation: 0.44
    wheel_radius: 0.08
    use_stamped_vel: false
```

### 3. Behavior Trees (Complex Tasks)

For complex autonomous behaviors:

```xml
<!-- behavior_trees/patrol_and_detect.xml -->
<root main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <Sequence>
      <ReactiveSequence>
        <!-- Check for detections -->
        <Condition ID="ObjectDetected"/>
        <Action ID="NavigateToObject"/>
        <Action ID="ExecutePickup"/>
      </ReactiveSequence>
      
      <!-- Default: Patrol -->
      <Action ID="PatrolWaypoints"/>
    </Sequence>
  </BehaviorTree>
</root>
```

### 4. Fleet Management Systems

For warehouse/logistics integration:

```python
# Integration with external fleet manager
class FleetBridge(Node):
    def __init__(self):
        # Subscribe to fleet commands
        self.fleet_sub = self.create_subscription(
            FleetCommand, '/fleet/commands', self.fleet_callback, 10
        )
        
        # Publish robot status
        self.status_pub = self.create_publisher(
            RobotStatus, '/fleet/robot_status', 10
        )
        
    def fleet_callback(self, msg):
        if msg.command == 'GOTO':
            self.send_nav_goal(msg.x, msg.y)
        elif msg.command == 'PICKUP':
            self.execute_pickup(msg.object_id)
```

### 5. Cloud Integration (AWS RoboMaker, etc.)

```python
# For cloud simulation and deployment
# Add to launch file:
cloud_bridge = Node(
    package='aws_robomaker_bridge',
    executable='bridge_node',
    parameters=[{
        'aws_region': 'us-west-2',
        'robot_name': 'detection_robot_1'
    }]
)
```

### 6. VLA (Vision-Language-Action) Models

For integrating learned policies (relevant to your research):

```python
class VLAIntegration(Node):
    """Bridge between Nav2/Detection and VLA model."""
    
    def __init__(self):
        # Detection input
        self.detection_sub = self.create_subscription(
            Detection3DArray, '/detections_3d', self.detection_cb, 10
        )
        
        # Language command input
        self.command_sub = self.create_subscription(
            String, '/vla/command', self.command_cb, 10
        )
        
        # VLA model
        self.vla_model = load_vla_model('path/to/model')
        
    def process_vla(self, image, language_command, detections):
        # Prepare observation
        obs = {
            'image': image,
            'language': language_command,
            'detections': detections,
            'robot_state': self.get_robot_state()
        }
        
        # Get action from VLA
        action = self.vla_model.predict(obs)
        
        # Convert to ROS command
        if action.type == 'navigate':
            self.send_nav_goal(action.x, action.y)
        elif action.type == 'manipulate':
            self.send_arm_command(action.joint_positions)
```

---

## Troubleshooting

### Common Issues

#### 1. "Transform timeout" errors

```bash
# Check TF tree
ros2 run tf2_tools view_frames

# Verify transforms are publishing
ros2 topic echo /tf --once

# Common fix: ensure all nodes use same time source
ros2 param set /my_node use_sim_time true
```

#### 2. Robot not moving

```bash
# Check cmd_vel is being published
ros2 topic echo /cmd_vel

# Check Nav2 lifecycle state
ros2 lifecycle list /controller_server
ros2 lifecycle list /planner_server

# Activate if needed
ros2 lifecycle set /controller_server activate
```

#### 3. Poor detection performance

```bash
# Check camera topic
ros2 topic hz /camera/color/image_raw

# Verify model is loaded
ros2 topic echo /detector/status

# Check GPU usage
nvidia-smi
```

#### 4. Multi-robot collisions

```yaml
# Increase safety margins in nav2_params.yaml
inflation_layer:
  inflation_radius: 0.8  # Increase from default

# Reduce speeds
controller_server:
  max_vel_x: 0.3
```

#### 5. Map not building correctly

```bash
# Verify scan data
ros2 topic echo /scan --once

# Check odometry
ros2 topic echo /odom --once

# Reduce speed during mapping
# Move slowly and avoid fast rotations
```

### Debug Tools

```bash
# Full system diagnostics
ros2 run rqt_graph rqt_graph
ros2 run rqt_tf_tree rqt_tf_tree
ros2 run rqt_console rqt_console

# Nav2 specific
ros2 run nav2_util lifecycle_bringup_cli

# Record for analysis
ros2 bag record -a -o debug_bag
```

---

## API Reference

### Services

| Service | Type | Description |
|---------|------|-------------|
| `/detector/enable` | std_srvs/SetBool | Enable/disable detection |
| `/detector/set_confidence` | nav2_detector/SetConfidence | Change confidence threshold |
| `/coordinator/assign_task` | nav2_detector/AssignTask | Assign task to robot |
| `/map_saver/save_map` | nav2_msgs/SaveMap | Save current map |

### Actions

| Action | Type | Description |
|--------|------|-------------|
| `/navigate_to_pose` | nav2_msgs/NavigateToPose | Navigate to goal |
| `/navigate_through_poses` | nav2_msgs/NavigateThroughPoses | Follow waypoints |
| `/follow_path` | nav2_msgs/FollowPath | Follow exact path |
| `/detect_and_approach` | nav2_detector/DetectAndApproach | Find and go to object |

### Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/detections` | vision_msgs/Detection2DArray | 2D detections |
| `/detections_3d` | vision_msgs/Detection3DArray | 3D detections |
| `/detections/annotated_image` | sensor_msgs/Image | Annotated camera image |
| `/plan` | nav_msgs/Path | Current planned path |
| `/local_costmap/costmap` | nav_msgs/OccupancyGrid | Local costmap |
| `/global_costmap/costmap` | nav_msgs/OccupancyGrid | Global costmap |

### Parameters

See configuration files in `config/` directory for complete parameter lists.

---

## License

MIT License - See LICENSE file for details.

## Contributing

1. Fork the repository
2. Create a feature branch
3. Submit a pull request

## Acknowledgments

- Nav2 Team for the navigation stack
- Ultralytics for YOLOv8
- TheConstruct for ROS2 educational resources
