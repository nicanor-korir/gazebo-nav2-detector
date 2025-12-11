#!/usr/bin/env python3
"""
Send Goal CLI
Simple command-line tool to send navigation goals.

Usage:
    ros2 run nav2_detector send_goal --x 2.0 --y 1.0
    ros2 run nav2_detector send_goal --x 2.0 --y 1.0 --theta 1.57
    ros2 run nav2_detector send_goal --robot robot1 --x 2.0 --y 1.0
    ros2 run nav2_detector send_goal --waypoints "0,0;1,1;2,0"
"""

import argparse
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
from action_msgs.msg import GoalStatus
import math
import sys


class GoalSender(Node):
    def __init__(self, namespace=''):
        super().__init__('goal_sender')
        
        prefix = f'/{namespace}' if namespace else ''
        
        self.nav_client = ActionClient(
            self, NavigateToPose, f'{prefix}/navigate_to_pose'
        )
        
        self.waypoint_client = ActionClient(
            self, NavigateThroughPoses, f'{prefix}/navigate_through_poses'
        )
        
        self.get_logger().info(f'Goal sender initialized (namespace: {namespace or "default"})')
    
    def create_pose(self, x, y, theta=0.0, frame='map'):
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(theta / 2)
        pose.pose.orientation.w = math.cos(theta / 2)
        return pose
    
    def send_goal(self, x, y, theta=0.0):
        """Send single navigation goal."""
        self.get_logger().info(f'Waiting for navigation server...')
        
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Navigation server not available!')
            return False
        
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.create_pose(x, y, theta)
        
        self.get_logger().info(f'Sending goal: ({x}, {y}, {theta})')
        
        future = self.nav_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected!')
            return False
        
        self.get_logger().info('Goal accepted, waiting for result...')
        
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        
        result = result_future.result()
        
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Goal reached successfully!')
            return True
        else:
            self.get_logger().warn(f'Goal failed with status: {result.status}')
            return False
    
    def send_waypoints(self, waypoints):
        """Send multiple waypoints."""
        self.get_logger().info(f'Waiting for waypoint server...')
        
        if not self.waypoint_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Waypoint server not available!')
            return False
        
        goal_msg = NavigateThroughPoses.Goal()
        goal_msg.poses = [self.create_pose(x, y) for x, y in waypoints]
        
        self.get_logger().info(f'Sending {len(waypoints)} waypoints')
        
        future = self.waypoint_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Waypoints rejected!')
            return False
        
        self.get_logger().info('Waypoints accepted, navigating...')
        
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        
        result = result_future.result()
        
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('All waypoints reached!')
            return True
        else:
            self.get_logger().warn(f'Waypoint navigation failed: {result.status}')
            return False


def parse_waypoints(waypoints_str):
    """Parse waypoints string like "0,0;1,1;2,0" into list of tuples."""
    waypoints = []
    for point in waypoints_str.split(';'):
        x, y = point.split(',')
        waypoints.append((float(x), float(y)))
    return waypoints


def main():
    parser = argparse.ArgumentParser(description='Send navigation goals')
    
    parser.add_argument('--x', type=float, help='Goal X position')
    parser.add_argument('--y', type=float, help='Goal Y position')
    parser.add_argument('--theta', type=float, default=0.0, help='Goal orientation (radians)')
    parser.add_argument('--robot', type=str, default='', help='Robot namespace (for multi-robot)')
    parser.add_argument('--waypoints', type=str, help='Waypoints as "x1,y1;x2,y2;..."')
    
    args = parser.parse_args()
    
    rclpy.init()
    
    sender = GoalSender(namespace=args.robot)
    
    try:
        if args.waypoints:
            waypoints = parse_waypoints(args.waypoints)
            success = sender.send_waypoints(waypoints)
        elif args.x is not None and args.y is not None:
            success = sender.send_goal(args.x, args.y, args.theta)
        else:
            print("Error: Specify --x and --y, or --waypoints")
            parser.print_help()
            success = False
        
        sys.exit(0 if success else 1)
        
    except KeyboardInterrupt:
        print("\nCancelled")
    finally:
        sender.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
