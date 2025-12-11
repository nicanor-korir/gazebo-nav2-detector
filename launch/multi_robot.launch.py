#!/usr/bin/env python3
"""
Multi-Robot Launch File
Launches multiple robots with namespaced Nav2 stacks and coordinator.

Usage:
    ros2 launch nav2_detector multi_robot.launch.py num_robots:=3
    ros2 launch nav2_detector multi_robot.launch.py num_robots:=5 world:=warehouse
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    GroupAction,
    OpaqueFunction,
    TimerAction
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from launch_ros.descriptions import ParameterValue
import subprocess


def spawn_robots(context, *args, **kwargs):
    """Dynamically spawn robots based on num_robots parameter."""
    pkg_dir = get_package_share_directory('nav2_detector')

    num_robots = int(LaunchConfiguration('num_robots').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    use_detection = LaunchConfiguration('use_detection').perform(context)

    nav2_params_file = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')
    detector_params_file = os.path.join(pkg_dir, 'config', 'detector_params.yaml')

    # Process xacro to get robot description
    urdf_file = os.path.join(pkg_dir, 'urdf', 'detection_robot.urdf.xacro')
    robot_description_content = subprocess.check_output(['xacro', urdf_file]).decode('utf-8')
    
    # Robot spawn positions (circular arrangement)
    import math
    spawn_positions = []
    radius = 2.0
    for i in range(num_robots):
        angle = 2 * math.pi * i / num_robots
        x = radius * math.cos(angle)
        y = radius * math.sin(angle)
        yaw = angle + math.pi  # Face center
        spawn_positions.append((x, y, yaw))
    
    robot_nodes = []
    
    for i in range(num_robots):
        robot_name = f'robot{i+1}'
        x, y, yaw = spawn_positions[i]
        
        # Create namespaced group for each robot
        robot_group = GroupAction([
            PushRosNamespace(robot_name),
            
            # Robot state publisher
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time == 'true',
                    'frame_prefix': f'{robot_name}/',
                    'robot_description': robot_description_content,
                }],
                remappings=[
                    ('/tf', 'tf'),
                    ('/tf_static', 'tf_static'),
                ]
            ),
            
            # Spawn robot in Gazebo
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                name=f'spawn_{robot_name}',
                arguments=[
                    '-entity', robot_name,
                    '-topic', f'/{robot_name}/robot_description',
                    '-x', str(x),
                    '-y', str(y),
                    '-z', '0.1',
                    '-Y', str(yaw),
                    '-robot_namespace', robot_name,
                ],
                output='screen'
            ),
            
            # AMCL
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {
                        'use_sim_time': use_sim_time == 'true',
                        'base_frame_id': f'{robot_name}/base_footprint',
                        'odom_frame_id': f'{robot_name}/odom',
                        'global_frame_id': 'map',
                        'scan_topic': f'/{robot_name}/scan',
                        'initial_pose.x': x,
                        'initial_pose.y': y,
                        'initial_pose.yaw': yaw,
                    }
                ],
                remappings=[
                    ('scan', f'/{robot_name}/scan'),
                    ('map', '/map'),
                ]
            ),
            
            # Nav2 Controller Server
            Node(
                package='nav2_controller',
                executable='controller_server',
                name='controller_server',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {
                        'use_sim_time': use_sim_time == 'true',
                        'robot_base_frame': f'{robot_name}/base_link',
                        'odom_topic': f'/{robot_name}/odom',
                    }
                ],
                remappings=[
                    ('cmd_vel', f'/{robot_name}/cmd_vel'),
                    ('odom', f'/{robot_name}/odom'),
                ]
            ),
            
            # Nav2 Planner Server
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {'use_sim_time': use_sim_time == 'true'}
                ],
                remappings=[
                    ('map', '/map'),
                ]
            ),
            
            # Nav2 Behavior Server
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {
                        'use_sim_time': use_sim_time == 'true',
                        'robot_base_frame': f'{robot_name}/base_link',
                        'local_frame': f'{robot_name}/odom',
                    }
                ],
                remappings=[
                    ('cmd_vel', f'/{robot_name}/cmd_vel'),
                ]
            ),
            
            # Nav2 BT Navigator
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {
                        'use_sim_time': use_sim_time == 'true',
                        'robot_base_frame': f'{robot_name}/base_link',
                        'odom_topic': f'/{robot_name}/odom',
                    }
                ]
            ),
            
            # Lifecycle manager for this robot's Nav2
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time == 'true',
                    'autostart': True,
                    'node_names': [
                        'controller_server',
                        'planner_server',
                        'behavior_server',
                        'bt_navigator',
                        'amcl'
                    ]
                }]
            ),
        ])
        
        robot_nodes.append(robot_group)
        
        # Add detector if enabled
        if use_detection == 'true':
            detector = Node(
                package='nav2_detector',
                executable='detector_node',
                name='detector_node',
                namespace=robot_name,
                output='screen',
                parameters=[
                    detector_params_file,
                    {
                        'use_sim_time': use_sim_time == 'true',
                        'image_topic': f'/{robot_name}/camera/color/image_raw',
                        'depth_topic': f'/{robot_name}/camera/depth/image_raw',
                    }
                ]
            )
            robot_nodes.append(detector)
    
    return robot_nodes


def generate_launch_description():
    pkg_dir = get_package_share_directory('nav2_detector')
    
    # Launch arguments
    declare_args = [
        DeclareLaunchArgument(
            'num_robots',
            default_value='3',
            description='Number of robots to spawn (1-10)'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time'
        ),
        DeclareLaunchArgument(
            'world',
            default_value='warehouse',
            description='World to load'
        ),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(pkg_dir, 'maps', 'warehouse.yaml'),
            description='Map file for navigation'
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
    ]
    
    # Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gazebo_ros'),
                'launch',
                'gazebo.launch.py'
            ])
        ]),
        launch_arguments={
            'world': PathJoinSubstitution([
                pkg_dir, 'worlds',
                [LaunchConfiguration('world'), '.sdf']
            ]),
        }.items()
    )
    
    # Map server (shared)
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'yaml_filename': LaunchConfiguration('map')
        }]
    )
    
    map_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['map_server']
        }]
    )
    
    # Multi-robot coordinator
    coordinator = Node(
        package='nav2_detector',
        executable='coordinator',
        name='multi_robot_coordinator',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_namespaces': [f'robot{i+1}' for i in range(10)],  # Max 10
            'collision_radius': 0.5,
            'priority_mode': 'distance',
        }]
    )
    
    # RViz
    rviz_config = os.path.join(pkg_dir, 'rviz', 'multi_robot.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )
    
    # Build launch description
    ld = LaunchDescription()
    
    for arg in declare_args:
        ld.add_action(arg)
    
    ld.add_action(gazebo)
    
    # Map server with delay
    ld.add_action(TimerAction(period=3.0, actions=[map_server, map_lifecycle]))
    
    # Robots with delay
    ld.add_action(TimerAction(
        period=5.0,
        actions=[OpaqueFunction(function=spawn_robots)]
    ))
    
    # Coordinator with delay
    ld.add_action(TimerAction(period=10.0, actions=[coordinator]))
    
    # RViz
    ld.add_action(TimerAction(period=3.0, actions=[rviz]))
    
    return ld
