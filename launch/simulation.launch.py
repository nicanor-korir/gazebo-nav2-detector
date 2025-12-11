#!/usr/bin/env python3
"""
Simulation Launch File
Launches only Gazebo world with robot (no Nav2 or SLAM).

Useful for:
- Testing robot model and sensors
- Developing custom controllers
- Collecting training data

Usage:
    ros2 launch nav2_detector simulation.launch.py
    ros2 launch nav2_detector simulation.launch.py world:=office
    ros2 launch nav2_detector simulation.launch.py world:=outdoor
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    ExecuteProcess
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
    # Get package directory
    pkg_dir = get_package_share_directory('nav2_detector')

    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    world = LaunchConfiguration('world', default='warehouse')
    gui = LaunchConfiguration('gui', default='true')
    rviz = LaunchConfiguration('rviz', default='false')
    spawn_x = LaunchConfiguration('spawn_x', default='0.0')
    spawn_y = LaunchConfiguration('spawn_y', default='0.0')
    spawn_yaw = LaunchConfiguration('spawn_yaw', default='0.0')

    # Declare arguments
    declare_args = [
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time'
        ),
        DeclareLaunchArgument(
            'world',
            default_value='warehouse',
            description='World to load: warehouse, office, outdoor, or path to .sdf'
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Show Gazebo GUI'
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Launch RViz (for sensor visualization)'
        ),
        DeclareLaunchArgument(
            'spawn_x',
            default_value='0.0',
            description='Robot spawn X position'
        ),
        DeclareLaunchArgument(
            'spawn_y',
            default_value='0.0',
            description='Robot spawn Y position'
        ),
        DeclareLaunchArgument(
            'spawn_yaw',
            default_value='0.0',
            description='Robot spawn yaw (radians)'
        ),
    ]

    # World file path - check if it's a name or full path
    world_file = PythonExpression([
        "'", world, "' if '/' in '", world, "' or '.sdf' in '", world,
        "' else '", os.path.join(pkg_dir, 'worlds'), "/' + '", world, "' + '.sdf'"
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
            'gui': gui,
        }.items()
    )

    # ======================================
    # Robot Description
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

    # Joint state publisher (for non-fixed joints)
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # ======================================
    # Spawn Robot
    # ======================================
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'detection_robot',
            '-topic', 'robot_description',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', '0.1',
            '-Y', spawn_yaw,
        ],
        output='screen'
    )

    # ======================================
    # Teleop (optional - for manual control)
    # ======================================
    # Uncomment to enable keyboard teleop
    # teleop = Node(
    #     package='teleop_twist_keyboard',
    #     executable='teleop_twist_keyboard',
    #     name='teleop',
    #     output='screen',
    #     prefix='xterm -e',  # Opens in new terminal
    # )

    # ======================================
    # RViz (for sensor visualization)
    # ======================================
    rviz_config = os.path.join(pkg_dir, 'rviz', 'nav2_detection.rviz')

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

    # Robot description and spawning (with delay)
    ld.add_action(TimerAction(
        period=2.0,
        actions=[
            robot_state_publisher,
            joint_state_publisher,
            spawn_robot
        ]
    ))

    # RViz (with delay)
    ld.add_action(TimerAction(
        period=3.0,
        actions=[rviz_node]
    ))

    return ld
