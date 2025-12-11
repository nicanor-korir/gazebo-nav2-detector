#!/usr/bin/env python3
"""
Nav2 Client Node with Detection Integration
Provides high-level navigation API and detection-triggered navigation.
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Path, OccupancyGrid
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses, ComputePathToPose
from nav2_msgs.srv import ManageLifecycleNodes, ClearEntireCostmap
from vision_msgs.msg import Detection3DArray
from std_msgs.msg import String
from std_srvs.srv import Trigger

from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState

import math
import numpy as np
from enum import Enum
from typing import Optional, List, Callable, Dict
from dataclasses import dataclass
import threading
import time


class NavigationState(Enum):
    IDLE = "idle"
    NAVIGATING = "navigating"
    APPROACHING_OBJECT = "approaching_object"
    WAITING = "waiting"
    FAILED = "failed"
    SUCCEEDED = "succeeded"


@dataclass
class NavigationResult:
    success: bool
    message: str
    final_pose: Optional[PoseStamped] = None
    path_length: float = 0.0
    navigation_time: float = 0.0


class Nav2DetectionClient(Node):
    """
    High-level Nav2 client with object detection integration.
    
    Features:
    - Asynchronous navigation to poses
    - Detection-triggered navigation
    - Path computation without execution
    - Multi-goal waypoint following
    - Costmap management
    - Lifecycle management
    """
    
    def __init__(self, namespace: str = ''):
        node_name = 'nav2_detection_client'
        if namespace:
            node_name = f'{namespace}_{node_name}'
        
        super().__init__(node_name)
        
        self.namespace = namespace
        self.callback_group = ReentrantCallbackGroup()
        
        # State
        self.state = NavigationState.IDLE
        self.current_goal: Optional[PoseStamped] = None
        self.current_path: Optional[Path] = None
        self.navigation_start_time: Optional[float] = None
        
        # Detection state
        self.latest_detections: Dict[str, dict] = {}
        self.detection_lock = threading.Lock()
        
        # Parameters
        self.declare_parameter('goal_tolerance', 0.25)
        self.declare_parameter('approach_distance', 0.5)
        self.declare_parameter('navigation_timeout', 120.0)
        self.declare_parameter('enable_detection_nav', True)
        
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.approach_distance = self.get_parameter('approach_distance').value
        self.navigation_timeout = self.get_parameter('navigation_timeout').value
        self.enable_detection_nav = self.get_parameter('enable_detection_nav').value
        
        # Prefix topics with namespace
        prefix = f'/{namespace}' if namespace else ''
        
        # Action clients
        self.nav_to_pose_client = ActionClient(
            self, NavigateToPose, f'{prefix}/navigate_to_pose',
            callback_group=self.callback_group
        )
        
        self.nav_through_poses_client = ActionClient(
            self, NavigateThroughPoses, f'{prefix}/navigate_through_poses',
            callback_group=self.callback_group
        )
        
        self.compute_path_client = ActionClient(
            self, ComputePathToPose, f'{prefix}/compute_path_to_pose',
            callback_group=self.callback_group
        )
        
        # Service clients
        self.clear_global_costmap_client = self.create_client(
            ClearEntireCostmap, f'{prefix}/global_costmap/clear_entirely_global_costmap',
            callback_group=self.callback_group
        )
        
        self.clear_local_costmap_client = self.create_client(
            ClearEntireCostmap, f'{prefix}/local_costmap/clear_entirely_local_costmap',
            callback_group=self.callback_group
        )
        
        # Subscribers
        self.detection_sub = self.create_subscription(
            Detection3DArray,
            f'{prefix}/detections_3d',
            self.detection_callback,
            10,
            callback_group=self.callback_group
        )
        
        self.path_sub = self.create_subscription(
            Path,
            f'{prefix}/plan',
            self.path_callback,
            10,
            callback_group=self.callback_group
        )
        
        # Publishers
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            f'{prefix}/initialpose',
            10
        )
        
        self.status_pub = self.create_publisher(
            String,
            f'{prefix}/nav_client/status',
            10
        )
        
        # Status timer
        self.status_timer = self.create_timer(
            1.0, self.publish_status, callback_group=self.callback_group
        )
        
        # Goal handles
        self._goal_handle = None
        self._result_future = None
        
        # Callbacks for external integration
        self.on_goal_reached: Optional[Callable] = None
        self.on_navigation_failed: Optional[Callable] = None
        self.on_detection: Optional[Callable] = None
        
        self.get_logger().info(f'Nav2 Detection Client initialized (namespace: {namespace or "default"})')
    
    # ==================== Detection Integration ====================
    
    def detection_callback(self, msg: Detection3DArray):
        """Process incoming 3D detections."""
        with self.detection_lock:
            for detection in msg.detections:
                if not detection.results:
                    continue
                
                class_id = detection.results[0].hypothesis.class_id
                confidence = detection.results[0].hypothesis.score
                
                self.latest_detections[class_id] = {
                    'class_id': class_id,
                    'confidence': confidence,
                    'pose': detection.bbox.center,
                    'timestamp': time.time(),
                    'header': msg.header
                }
        
        if self.on_detection:
            self.on_detection(msg)
    
    def get_detection(self, class_id: str, max_age: float = 2.0) -> Optional[dict]:
        """Get latest detection of specified class."""
        with self.detection_lock:
            if class_id not in self.latest_detections:
                return None
            
            detection = self.latest_detections[class_id]
            age = time.time() - detection['timestamp']
            
            if age > max_age:
                return None
            
            return detection
    
    def get_all_detections(self, max_age: float = 2.0) -> Dict[str, dict]:
        """Get all recent detections."""
        with self.detection_lock:
            current_time = time.time()
            return {
                k: v for k, v in self.latest_detections.items()
                if current_time - v['timestamp'] <= max_age
            }
    
    async def navigate_to_detection(
        self,
        class_id: str,
        offset_distance: float = None
    ) -> NavigationResult:
        """Navigate to a detected object."""
        if offset_distance is None:
            offset_distance = self.approach_distance
        
        detection = self.get_detection(class_id)
        
        if detection is None:
            return NavigationResult(
                success=False,
                message=f"No recent detection of class '{class_id}'"
            )
        
        # Calculate approach pose (offset from object)
        obj_pose = detection['pose']
        
        # Simple approach: move toward object but stop at offset distance
        # In a real system, you'd compute approach direction based on robot pose
        goal = PoseStamped()
        goal.header.frame_id = detection['header'].frame_id
        goal.header.stamp = self.get_clock().now().to_msg()
        
        # Offset in x direction (assumes object is in front)
        goal.pose.position.x = obj_pose.position.x - offset_distance
        goal.pose.position.y = obj_pose.position.y
        goal.pose.position.z = 0.0
        goal.pose.orientation.w = 1.0
        
        self.state = NavigationState.APPROACHING_OBJECT
        self.get_logger().info(f"Navigating to detection: {class_id}")
        
        return await self.navigate_to_pose(goal)
    
    # ==================== Core Navigation ====================
    
    async def navigate_to_pose(
        self,
        goal_pose: PoseStamped,
        behavior_tree: str = ''
    ) -> NavigationResult:
        """
        Navigate to a goal pose.
        
        Args:
            goal_pose: Target pose
            behavior_tree: Optional custom behavior tree XML
        
        Returns:
            NavigationResult with success status and details
        """
        self.get_logger().info(
            f"Navigating to ({goal_pose.pose.position.x:.2f}, "
            f"{goal_pose.pose.position.y:.2f})"
        )
        
        # Wait for action server
        if not self.nav_to_pose_client.wait_for_server(timeout_sec=10.0):
            return NavigationResult(
                success=False,
                message="Navigation action server not available"
            )
        
        # Create goal
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = goal_pose
        if behavior_tree:
            goal_msg.behavior_tree = behavior_tree
        
        # Update state
        self.state = NavigationState.NAVIGATING
        self.current_goal = goal_pose
        self.navigation_start_time = time.time()
        
        # Send goal
        self._goal_handle = await self.nav_to_pose_client.send_goal_async(
            goal_msg,
            feedback_callback=self._navigation_feedback_callback
        )
        
        if not self._goal_handle.accepted:
            self.state = NavigationState.FAILED
            return NavigationResult(
                success=False,
                message="Navigation goal was rejected"
            )
        
        self.get_logger().info("Navigation goal accepted")
        
        # Wait for result
        self._result_future = await self._goal_handle.get_result_async()
        
        # Process result
        status = self._result_future.status
        nav_time = time.time() - self.navigation_start_time
        
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.state = NavigationState.SUCCEEDED
            result = NavigationResult(
                success=True,
                message="Navigation succeeded",
                final_pose=goal_pose,
                navigation_time=nav_time
            )
            
            if self.on_goal_reached:
                self.on_goal_reached(result)
            
            return result
        else:
            self.state = NavigationState.FAILED
            result = NavigationResult(
                success=False,
                message=f"Navigation failed with status: {status}",
                navigation_time=nav_time
            )
            
            if self.on_navigation_failed:
                self.on_navigation_failed(result)
            
            return result
    
    async def navigate_through_poses(
        self,
        poses: List[PoseStamped],
        behavior_tree: str = ''
    ) -> NavigationResult:
        """Navigate through a sequence of waypoints."""
        self.get_logger().info(f"Navigating through {len(poses)} waypoints")
        
        if not self.nav_through_poses_client.wait_for_server(timeout_sec=10.0):
            return NavigationResult(
                success=False,
                message="NavigateThroughPoses action server not available"
            )
        
        goal_msg = NavigateThroughPoses.Goal()
        goal_msg.poses = poses
        if behavior_tree:
            goal_msg.behavior_tree = behavior_tree
        
        self.state = NavigationState.NAVIGATING
        self.navigation_start_time = time.time()
        
        goal_handle = await self.nav_through_poses_client.send_goal_async(
            goal_msg,
            feedback_callback=self._waypoint_feedback_callback
        )
        
        if not goal_handle.accepted:
            self.state = NavigationState.FAILED
            return NavigationResult(success=False, message="Waypoint goal rejected")
        
        result = await goal_handle.get_result_async()
        nav_time = time.time() - self.navigation_start_time
        
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.state = NavigationState.SUCCEEDED
            return NavigationResult(
                success=True,
                message=f"Completed {len(poses)} waypoints",
                navigation_time=nav_time
            )
        else:
            self.state = NavigationState.FAILED
            return NavigationResult(
                success=False,
                message="Waypoint navigation failed",
                navigation_time=nav_time
            )
    
    async def compute_path(
        self,
        goal_pose: PoseStamped,
        start_pose: Optional[PoseStamped] = None,
        planner_id: str = ''
    ) -> Optional[Path]:
        """
        Compute path without executing.
        Useful for path visualization or cost estimation.
        """
        if not self.compute_path_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("ComputePathToPose action server not available")
            return None
        
        goal_msg = ComputePathToPose.Goal()
        goal_msg.goal = goal_pose
        if start_pose:
            goal_msg.start = start_pose
        if planner_id:
            goal_msg.planner_id = planner_id
        
        goal_handle = await self.compute_path_client.send_goal_async(goal_msg)
        
        if not goal_handle.accepted:
            return None
        
        result = await goal_handle.get_result_async()
        
        if result.result.path.poses:
            path_length = self._compute_path_length(result.result.path)
            self.get_logger().info(
                f"Path computed: {len(result.result.path.poses)} poses, "
                f"{path_length:.2f}m"
            )
            return result.result.path
        
        return None
    
    def cancel_navigation(self):
        """Cancel current navigation goal."""
        if self._goal_handle is not None:
            self.get_logger().info("Canceling navigation")
            self._goal_handle.cancel_goal_async()
            self.state = NavigationState.IDLE
    
    # ==================== Costmap Management ====================
    
    async def clear_costmaps(self):
        """Clear both local and global costmaps."""
        self.get_logger().info("Clearing costmaps")
        
        if self.clear_global_costmap_client.wait_for_service(timeout_sec=2.0):
            await self.clear_global_costmap_client.call_async(
                ClearEntireCostmap.Request()
            )
        
        if self.clear_local_costmap_client.wait_for_service(timeout_sec=2.0):
            await self.clear_local_costmap_client.call_async(
                ClearEntireCostmap.Request()
            )
    
    # ==================== Pose Management ====================
    
    def set_initial_pose(
        self,
        x: float,
        y: float,
        theta: float = 0.0,
        frame_id: str = 'map'
    ):
        """Set robot's initial pose for localization."""
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.frame_id = frame_id
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        
        pose_msg.pose.pose.position.x = x
        pose_msg.pose.pose.position.y = y
        pose_msg.pose.pose.position.z = 0.0
        
        pose_msg.pose.pose.orientation.z = math.sin(theta / 2)
        pose_msg.pose.pose.orientation.w = math.cos(theta / 2)
        
        # Set covariance (diagonal)
        pose_msg.pose.covariance[0] = 0.25  # x
        pose_msg.pose.covariance[7] = 0.25  # y
        pose_msg.pose.covariance[35] = 0.0685  # theta
        
        self.initial_pose_pub.publish(pose_msg)
        self.get_logger().info(f"Set initial pose: ({x}, {y}, {theta})")
    
    @staticmethod
    def create_pose(
        x: float,
        y: float,
        theta: float = 0.0,
        frame_id: str = 'map'
    ) -> PoseStamped:
        """Helper to create PoseStamped message."""
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(theta / 2)
        pose.pose.orientation.w = math.cos(theta / 2)
        return pose
    
    # ==================== Callbacks ====================
    
    def _navigation_feedback_callback(self, feedback_msg):
        """Handle navigation feedback."""
        feedback = feedback_msg.feedback
        self.get_logger().debug(
            f"Distance remaining: {feedback.distance_remaining:.2f}m, "
            f"ETA: {feedback.estimated_time_remaining.sec}s"
        )
    
    def _waypoint_feedback_callback(self, feedback_msg):
        """Handle waypoint navigation feedback."""
        feedback = feedback_msg.feedback
        self.get_logger().debug(
            f"Current waypoint: {feedback.current_waypoint}"
        )
    
    def path_callback(self, msg: Path):
        """Store current planned path."""
        self.current_path = msg
    
    def publish_status(self):
        """Publish navigation status."""
        status_msg = String()
        status_msg.data = f"state={self.state.value}"
        
        if self.current_goal:
            status_msg.data += (
                f", goal=({self.current_goal.pose.position.x:.2f}, "
                f"{self.current_goal.pose.position.y:.2f})"
            )
        
        self.status_pub.publish(status_msg)
    
    # ==================== Utilities ====================
    
    def _compute_path_length(self, path: Path) -> float:
        """Compute total path length."""
        length = 0.0
        poses = path.poses
        
        for i in range(1, len(poses)):
            dx = poses[i].pose.position.x - poses[i-1].pose.position.x
            dy = poses[i].pose.position.y - poses[i-1].pose.position.y
            length += math.sqrt(dx*dx + dy*dy)
        
        return length
    
    def get_state(self) -> NavigationState:
        """Get current navigation state."""
        return self.state
    
    def is_navigating(self) -> bool:
        """Check if currently navigating."""
        return self.state in [
            NavigationState.NAVIGATING,
            NavigationState.APPROACHING_OBJECT
        ]


async def main():
    rclpy.init()
    
    client = Nav2DetectionClient()
    executor = MultiThreadedExecutor()
    executor.add_node(client)
    
    # Example: Navigate to a pose
    goal = client.create_pose(2.0, 1.0, 0.0)
    
    # Run in background
    import asyncio
    
    async def navigate():
        result = await client.navigate_to_pose(goal)
        print(f"Navigation result: {result}")
    
    try:
        asyncio.get_event_loop().run_until_complete(navigate())
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        client.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    import asyncio
    asyncio.run(main())
