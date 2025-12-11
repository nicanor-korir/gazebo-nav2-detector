#!/usr/bin/env python3
"""
Navigation Launch File
Launches Nav2 navigation with a pre-built map (no SLAM).

Usage:
    ros2 launch nav2_detector navigation.launch.py map:=/path/to/map.yaml
    ros2 launch nav2_detector navigation.launch.py map:=warehouse use_sim_time:=true
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    GroupAction,
    TimerAction
)
from launch.conditions import IfCondition
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
    Command
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    # Get package directories
    pkg_dir = get_package_share_directory('nav2_detector')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    map_file = LaunchConfiguration('map', default='warehouse')
    use_detection = LaunchConfiguration('use_detection', default='true')
    rviz = LaunchConfiguration('rviz', default='true')
    world = LaunchConfiguration('world', default='warehouse')
    autostart = LaunchConfiguration('autostart', default='true')

    # Config files
    nav2_params_file = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')
    detector_params_file = os.path.join(pkg_dir, 'config', 'detector_params.yaml')
    rviz_config = os.path.join(pkg_dir, 'rviz', 'nav2_detection.rviz')

    # Declare arguments
    declare_args = [
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time'
        ),
        DeclareLaunchArgument(
            'map',
            default_value='warehouse',
            description='Map name (warehouse, office) or full path to map.yaml'
        ),
        DeclareLaunchArgument(
            'use_detection',
            default_value='true',
            description='Enable object detection'
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Launch RViz'
        ),
        DeclareLaunchArgument(
            'world',
            default_value='warehouse',
            description='Gazebo world to load'
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically start Nav2 lifecycle nodes'
        ),
    ]

    # Resolve map file path
    # If map is just a name like 'warehouse', convert to full path
    # Otherwise use as-is
    map_yaml = PythonExpression([
        "'", map_file, "' if '/' in '", map_file, "' or '.yaml' in '", map_file,
        "' else '", os.path.join(pkg_dir, 'maps'), "/' + '", map_file, "' + '.yaml'"
    ])

    # World file
    world_file = PathJoinSubstitution([
        pkg_dir, 'worlds',
        PythonExpression(["'", world, ".sdf'"])
    ])

    # ======================================
    # Gazebo Simulation (optional, for sim_time)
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
        }.items(),
        condition=IfCondition(use_sim_time)
    )

    # ======================================
    # Robot Description & Spawning
    # ======================================
    urdf_file = os.path.join(pkg_dir, 'urdf', 'detection_robot.urdf.xacro')
    robot_description = Command(['xacro ', urdf_file])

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

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'detection_robot',
            '-topic', 'robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.1',
        ],
        output='screen',
        condition=IfCondition(use_sim_time)
    )

    # ======================================
    # Map Server
    # ======================================
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'yaml_filename': map_yaml
        }]
    )

    # ======================================
    # AMCL Localization
    # ======================================
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            nav2_params_file,
            {'use_sim_time': use_sim_time}
        ]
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
            'autostart': autostart,
        }.items()
    )

    # ======================================
    # Lifecycle Manager for Map Server & AMCL
    # ======================================
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'node_names': ['map_server', 'amcl']
        }]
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
            {'use_sim_time': use_sim_time}
        ],
        condition=IfCondition(use_detection)
    )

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
        arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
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

    # Launch Gazebo (if simulation)
    ld.add_action(gazebo)

    # Robot (with delay)
    ld.add_action(TimerAction(
        period=2.0,
        actions=[robot_state_publisher, spawn_robot]
    ))

    # Map server and localization (with delay)
    ld.add_action(TimerAction(
        period=4.0,
        actions=[map_server, amcl, lifecycle_manager]
    ))

    # Nav2 (with delay)
    ld.add_action(TimerAction(
        period=6.0,
        actions=[nav2_bringup]
    ))

    # Detection (with delay)
    ld.add_action(TimerAction(
        period=8.0,
        actions=[detector_node, nav2_client]
    ))

    # RViz
    ld.add_action(TimerAction(
        period=3.0,
        actions=[rviz_node]
    ))

    return ld
