#!/usr/bin/env python3
"""
Single Robot Launch File
Launches: Gazebo + Robot + SLAM/Map + Nav2 + Detection

Usage:
    ros2 launch nav2_detector single_robot.launch.py
    ros2 launch nav2_detector single_robot.launch.py world:=warehouse slam:=true
    ros2 launch nav2_detector single_robot.launch.py map:=/path/to/map.yaml slam:=false
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    GroupAction,
    SetEnvironmentVariable,
    TimerAction
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
    Command
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    # Get package directories
    pkg_dir = get_package_share_directory('nav2_detector')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    world = LaunchConfiguration('world', default='warehouse')
    slam = LaunchConfiguration('slam', default='true')
    slam_backend = LaunchConfiguration('slam_backend', default='slam_toolbox')
    map_file = LaunchConfiguration('map', default='')
    use_detection = LaunchConfiguration('use_detection', default='false')
    model_path = LaunchConfiguration('model_path', default='yolov8n.pt')
    rviz = LaunchConfiguration('rviz', default='true')

    # Paths
    nav2_params_file = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')
    slam_params_file = os.path.join(pkg_dir, 'config', 'slam_toolbox_params.yaml')
    detector_params_file = os.path.join(pkg_dir, 'config', 'detector_params.yaml')
    rviz_config_file = os.path.join(pkg_dir, 'rviz', 'nav2_detection.rviz')

    # Robot description - process xacro
    robot_description_file = os.path.join(pkg_dir, 'urdf', 'detection_robot.urdf.xacro')
    robot_description = Command(['xacro ', robot_description_file])

    # World file path
    world_file = PathJoinSubstitution([
        pkg_dir, 'worlds',
        PythonExpression(["'", world, ".sdf'"])
    ])
    
    # Declare launch arguments
    declare_args = [
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock'
        ),
        DeclareLaunchArgument(
            'world',
            default_value='warehouse',
            description='World to load: warehouse, office, outdoor, or path to .sdf'
        ),
        DeclareLaunchArgument(
            'slam',
            default_value='true',
            description='Enable SLAM (true) or use existing map (false)'
        ),
        DeclareLaunchArgument(
            'slam_backend',
            default_value='slam_toolbox',
            description='SLAM backend: slam_toolbox, cartographer, rtabmap'
        ),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Path to map YAML file (used when slam:=false)'
        ),
        DeclareLaunchArgument(
            'use_detection',
            default_value='true',
            description='Enable object detection'
        ),
        DeclareLaunchArgument(
            'model_path',
            default_value='models/best.pt',
            description='Path to YOLOv8 model'
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Launch RViz'
        ),
    ]
    
    # ======================================
    # Gazebo Simulation
    # ======================================
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gazebo_ros'),
                'launch',
                'gazebo.launch.py'
            ])
        ]),
        launch_arguments={
            'world': world_file,
            'verbose': 'false',
        }.items()
    )
    
    # ======================================
    # Robot Spawning
    # ======================================
    # Robot state publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': ParameterValue(robot_description, value_type=str)
        }]
    )
    
    # Spawn robot in Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'detection_robot',
            '-topic', 'robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.1',
            '-Y', '0.0'
        ],
        output='screen'
    )
    
    # ======================================
    # SLAM
    # ======================================
    # SLAM Toolbox
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_params_file,
            {'use_sim_time': use_sim_time}
        ],
        condition=IfCondition(
            PythonExpression([
                "'", slam, "' == 'true' and '", slam_backend, "' == 'slam_toolbox'"
            ])
        )
    )
    
    # Cartographer (alternative)
    cartographer = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '-configuration_directory', os.path.join(pkg_dir, 'config'),
            '-configuration_basename', 'cartographer.lua'
        ],
        remappings=[
            ('scan', 'scan'),
            ('odom', 'odom'),
        ],
        condition=IfCondition(
            PythonExpression([
                "'", slam, "' == 'true' and '", slam_backend, "' == 'cartographer'"
            ])
        )
    )
    
    # Cartographer occupancy grid
    cartographer_grid = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-resolution', '0.05'],
        condition=IfCondition(
            PythonExpression([
                "'", slam, "' == 'true' and '", slam_backend, "' == 'cartographer'"
            ])
        )
    )
    
    # ======================================
    # Map Server (when not using SLAM)
    # ======================================
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'yaml_filename': map_file
        }],
        condition=UnlessCondition(slam)
    )
    
    map_server_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server']
        }],
        condition=UnlessCondition(slam)
    )
    
    # ======================================
    # Nav2 Navigation Stack
    # ======================================
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'),
                'launch',
                'navigation_launch.py'
            ])
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_file,
            'autostart': 'true',
        }.items()
    )
    
    # AMCL for localization (when using map, not SLAM)
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            nav2_params_file,
            {'use_sim_time': use_sim_time}
        ],
        condition=UnlessCondition(slam)
    )
    
    # ======================================
    # Object Detection
    # ======================================
    detector_node = Node(
        package='nav2_detector',
        executable='detector_node',
        name='detector_node',
        output='screen',
        parameters=[
            detector_params_file,
            {
                'use_sim_time': use_sim_time,
                'model_path': model_path,
            }
        ],
        condition=IfCondition(use_detection)
    )
    
    # Nav2 Detection Client
    nav2_client = Node(
        package='nav2_detector',
        executable='nav2_client',
        name='nav2_client',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'enable_detection_nav': use_detection,
        }]
    )
    
    # ======================================
    # RViz
    # ======================================
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file] if os.path.exists(rviz_config_file) else [],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(rviz)
    )
    
    # ======================================
    # Build Launch Description
    # ======================================
    ld = LaunchDescription()
    
    # Add arguments
    for arg in declare_args:
        ld.add_action(arg)
    
    # Add simulation
    ld.add_action(gazebo)
    
    # Add robot (with delay to let Gazebo start)
    ld.add_action(TimerAction(
        period=2.0,
        actions=[robot_state_publisher, spawn_robot]
    ))
    
    # Add SLAM or map server (with delay)
    ld.add_action(TimerAction(
        period=5.0,
        actions=[
            slam_toolbox,
            cartographer,
            cartographer_grid,
            map_server,
            map_server_lifecycle,
        ]
    ))
    
    # Add Nav2 (with delay)
    ld.add_action(TimerAction(
        period=8.0,
        actions=[nav2_bringup, amcl]
    ))
    
    # Add detection and client (with delay)
    ld.add_action(TimerAction(
        period=10.0,
        actions=[detector_node, nav2_client]
    ))
    
    # Add RViz
    ld.add_action(TimerAction(
        period=3.0,
        actions=[rviz_node]
    ))
    
    return ld
