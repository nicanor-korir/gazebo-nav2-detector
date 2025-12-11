#!/usr/bin/env python3
"""
SLAM Launch File
Launches SLAM with choice of backend (SLAM Toolbox, Cartographer, RTABMap).

Usage:
    ros2 launch nav2_detector slam.launch.py
    ros2 launch nav2_detector slam.launch.py slam_backend:=cartographer
    ros2 launch nav2_detector slam.launch.py slam_backend:=rtabmap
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

    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    slam_backend = LaunchConfiguration('slam_backend', default='slam_toolbox')
    world = LaunchConfiguration('world', default='warehouse')
    rviz = LaunchConfiguration('rviz', default='true')

    # Config file paths
    slam_toolbox_params = os.path.join(pkg_dir, 'config', 'slam_toolbox_params.yaml')
    cartographer_config_dir = os.path.join(pkg_dir, 'config')
    rviz_config = os.path.join(pkg_dir, 'rviz', 'nav2_detection.rviz')

    # Declare arguments
    declare_args = [
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time'
        ),
        DeclareLaunchArgument(
            'slam_backend',
            default_value='slam_toolbox',
            description='SLAM backend: slam_toolbox, cartographer, rtabmap'
        ),
        DeclareLaunchArgument(
            'world',
            default_value='warehouse',
            description='World to load in Gazebo'
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Launch RViz'
        ),
    ]

    # World file path
    world_file = PathJoinSubstitution([
        pkg_dir, 'worlds',
        PythonExpression(["'", world, ".sdf'"])
    ])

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
        output='screen'
    )

    # ======================================
    # SLAM Toolbox
    # ======================================
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_toolbox_params,
            {'use_sim_time': use_sim_time}
        ],
        condition=IfCondition(
            PythonExpression(["'", slam_backend, "' == 'slam_toolbox'"])
        )
    )

    # ======================================
    # Cartographer
    # ======================================
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '-configuration_directory', cartographer_config_dir,
            '-configuration_basename', 'cartographer.lua'
        ],
        remappings=[
            ('scan', 'scan'),
            ('odom', 'odom'),
        ],
        condition=IfCondition(
            PythonExpression(["'", slam_backend, "' == 'cartographer'"])
        )
    )

    cartographer_occupancy_grid = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'resolution': 0.05}
        ],
        condition=IfCondition(
            PythonExpression(["'", slam_backend, "' == 'cartographer'"])
        )
    )

    # ======================================
    # RTABMap
    # ======================================
    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'map_frame_id': 'map',
            'subscribe_depth': True,
            'subscribe_rgb': True,
            'subscribe_scan': True,
            'approx_sync': True,
            'queue_size': 10,
            # RTAB-Map parameters
            'Mem/IncrementalMemory': 'true',
            'Mem/InitWMWithAllNodes': 'false',
            'RGBD/NeighborLinkRefining': 'true',
            'RGBD/ProximityBySpace': 'true',
            'RGBD/AngularUpdate': '0.1',
            'RGBD/LinearUpdate': '0.1',
            'Grid/FromDepth': 'true',
        }],
        remappings=[
            ('rgb/image', '/camera/color/image_raw'),
            ('rgb/camera_info', '/camera/color/camera_info'),
            ('depth/image', '/camera/depth/image_raw'),
            ('scan', '/scan'),
        ],
        condition=IfCondition(
            PythonExpression(["'", slam_backend, "' == 'rtabmap'"])
        )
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

    # Launch Gazebo
    ld.add_action(gazebo)

    # Spawn robot (with delay)
    ld.add_action(TimerAction(
        period=2.0,
        actions=[robot_state_publisher, spawn_robot]
    ))

    # Start SLAM (with delay)
    ld.add_action(TimerAction(
        period=5.0,
        actions=[
            slam_toolbox,
            cartographer_node,
            cartographer_occupancy_grid,
            rtabmap
        ]
    ))

    # Launch RViz
    ld.add_action(TimerAction(
        period=3.0,
        actions=[rviz_node]
    ))

    return ld
