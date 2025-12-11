#!/usr/bin/env python3
"""
Detection Costmap Layer
Custom Nav2 costmap layer that adds detected objects as obstacles.

This module provides a costmap layer plugin that subscribes to detection
messages and adds detected objects to the costmap as temporary obstacles.

Note: This is a Python implementation for reference. For production use,
a C++ plugin would be more efficient.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseArray, Pose
from nav_msgs.msg import OccupancyGrid
from vision_msgs.msg import Detection3DArray
import numpy as np
import threading
from typing import Dict, List, Tuple, Optional
from dataclasses import dataclass
import time


@dataclass
class DetectedObstacle:
    """Represents a detected object as an obstacle."""
    class_id: str
    x: float
    y: float
    radius: float
    confidence: float
    timestamp: float
    lifetime: float = 5.0  # seconds

    def is_expired(self) -> bool:
        return time.time() - self.timestamp > self.lifetime


class DetectionCostmapLayer(Node):
    """
    A node that maintains detected objects and publishes them as obstacles.

    This is a standalone node approach. For a true Nav2 costmap layer plugin,
    you would need to implement this in C++ inheriting from nav2_costmap_2d::Layer.

    This node:
    1. Subscribes to 3D detections
    2. Maintains a list of detected obstacles with lifetimes
    3. Publishes an obstacle grid that can be combined with the costmap
    """

    def __init__(self):
        super().__init__('detection_costmap_layer')

        # Parameters
        self.declare_parameter('detection_topic', '/detections_3d')
        self.declare_parameter('output_topic', '/detection_obstacles')
        self.declare_parameter('obstacle_radius', 0.3)  # meters
        self.declare_parameter('obstacle_lifetime', 5.0)  # seconds
        self.declare_parameter('update_rate', 5.0)  # Hz
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('resolution', 0.05)  # meters/cell
        self.declare_parameter('width', 10.0)  # meters
        self.declare_parameter('height', 10.0)  # meters
        self.declare_parameter('confidence_threshold', 0.5)

        # Get parameters
        detection_topic = self.get_parameter('detection_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.obstacle_radius = self.get_parameter('obstacle_radius').value
        self.obstacle_lifetime = self.get_parameter('obstacle_lifetime').value
        update_rate = self.get_parameter('update_rate').value
        self.map_frame = self.get_parameter('map_frame').value
        self.resolution = self.get_parameter('resolution').value
        self.width = self.get_parameter('width').value
        self.height = self.get_parameter('height').value
        self.confidence_threshold = self.get_parameter('confidence_threshold').value

        # Obstacles storage
        self.obstacles: Dict[str, DetectedObstacle] = {}
        self.obstacles_lock = threading.Lock()

        # QoS for sensor data
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )

        # Subscribers
        self.detection_sub = self.create_subscription(
            Detection3DArray,
            detection_topic,
            self.detection_callback,
            sensor_qos
        )

        # Also subscribe to pose array (simpler format)
        self.poses_sub = self.create_subscription(
            PoseArray,
            '/detections/poses',
            self.poses_callback,
            sensor_qos
        )

        # Publishers
        self.obstacle_grid_pub = self.create_publisher(
            OccupancyGrid,
            output_topic,
            10
        )

        self.obstacle_poses_pub = self.create_publisher(
            PoseArray,
            '/detection_obstacles/poses',
            10
        )

        # Timer for publishing obstacles
        self.update_timer = self.create_timer(
            1.0 / update_rate,
            self.update_callback
        )

        # Timer for cleanup
        self.cleanup_timer = self.create_timer(
            1.0,
            self.cleanup_callback
        )

        self.get_logger().info(
            f'Detection Costmap Layer initialized. '
            f'Listening on {detection_topic}'
        )

    def detection_callback(self, msg: Detection3DArray):
        """Process incoming 3D detections."""
        with self.obstacles_lock:
            for detection in msg.detections:
                if not detection.results:
                    continue

                # Get best hypothesis
                best_result = max(
                    detection.results,
                    key=lambda r: r.hypothesis.score
                )

                if best_result.hypothesis.score < self.confidence_threshold:
                    continue

                # Create obstacle
                class_id = best_result.hypothesis.class_id
                pose = detection.bbox.center

                obstacle_id = f"{class_id}_{pose.position.x:.2f}_{pose.position.y:.2f}"

                self.obstacles[obstacle_id] = DetectedObstacle(
                    class_id=class_id,
                    x=pose.position.x,
                    y=pose.position.y,
                    radius=max(
                        detection.bbox.size.x,
                        detection.bbox.size.y
                    ) / 2 + 0.1,  # Add margin
                    confidence=best_result.hypothesis.score,
                    timestamp=time.time(),
                    lifetime=self.obstacle_lifetime
                )

    def poses_callback(self, msg: PoseArray):
        """Process detection poses (simpler format)."""
        with self.obstacles_lock:
            for i, pose in enumerate(msg.poses):
                obstacle_id = f"detection_{i}_{pose.position.x:.2f}_{pose.position.y:.2f}"

                self.obstacles[obstacle_id] = DetectedObstacle(
                    class_id=f"object_{i}",
                    x=pose.position.x,
                    y=pose.position.y,
                    radius=self.obstacle_radius,
                    confidence=1.0,
                    timestamp=time.time(),
                    lifetime=self.obstacle_lifetime
                )

    def cleanup_callback(self):
        """Remove expired obstacles."""
        with self.obstacles_lock:
            expired = [
                k for k, v in self.obstacles.items()
                if v.is_expired()
            ]
            for key in expired:
                del self.obstacles[key]

            if expired:
                self.get_logger().debug(
                    f'Removed {len(expired)} expired obstacles'
                )

    def update_callback(self):
        """Publish obstacle grid."""
        with self.obstacles_lock:
            obstacles = list(self.obstacles.values())

        if not obstacles:
            return

        # Create occupancy grid
        grid = self._create_obstacle_grid(obstacles)
        self.obstacle_grid_pub.publish(grid)

        # Publish poses for visualization
        poses_msg = PoseArray()
        poses_msg.header.frame_id = self.map_frame
        poses_msg.header.stamp = self.get_clock().now().to_msg()

        for obs in obstacles:
            pose = Pose()
            pose.position.x = obs.x
            pose.position.y = obs.y
            pose.position.z = 0.0
            pose.orientation.w = 1.0
            poses_msg.poses.append(pose)

        self.obstacle_poses_pub.publish(poses_msg)

    def _create_obstacle_grid(
        self,
        obstacles: List[DetectedObstacle]
    ) -> OccupancyGrid:
        """Create an occupancy grid with detected obstacles."""
        grid = OccupancyGrid()
        grid.header.frame_id = self.map_frame
        grid.header.stamp = self.get_clock().now().to_msg()

        # Grid dimensions
        grid.info.resolution = self.resolution
        grid.info.width = int(self.width / self.resolution)
        grid.info.height = int(self.height / self.resolution)

        # Center the grid on origin
        grid.info.origin.position.x = -self.width / 2
        grid.info.origin.position.y = -self.height / 2
        grid.info.origin.position.z = 0.0
        grid.info.origin.orientation.w = 1.0

        # Initialize with unknown (-1) or free (0)
        data = np.zeros(
            (grid.info.height, grid.info.width),
            dtype=np.int8
        )

        # Add obstacles
        for obs in obstacles:
            # Convert world coordinates to grid cells
            cx = int((obs.x - grid.info.origin.position.x) / self.resolution)
            cy = int((obs.y - grid.info.origin.position.y) / self.resolution)

            # Obstacle radius in cells
            radius_cells = int(obs.radius / self.resolution)

            # Draw filled circle
            for dy in range(-radius_cells, radius_cells + 1):
                for dx in range(-radius_cells, radius_cells + 1):
                    if dx*dx + dy*dy <= radius_cells*radius_cells:
                        gx = cx + dx
                        gy = cy + dy

                        if 0 <= gx < grid.info.width and 0 <= gy < grid.info.height:
                            # Scale cost by confidence
                            cost = int(100 * obs.confidence)
                            data[gy, gx] = max(data[gy, gx], cost)

        grid.data = data.flatten().tolist()
        return grid

    def get_obstacles(self) -> List[DetectedObstacle]:
        """Get current list of obstacles."""
        with self.obstacles_lock:
            return list(self.obstacles.values())

    def clear_obstacles(self):
        """Clear all obstacles."""
        with self.obstacles_lock:
            self.obstacles.clear()
        self.get_logger().info('Cleared all detection obstacles')


def main(args=None):
    rclpy.init(args=args)

    node = DetectionCostmapLayer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
