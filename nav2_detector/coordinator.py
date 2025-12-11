#!/usr/bin/env python3
"""
Multi-Robot Coordinator
Handles task allocation, collision avoidance, and fleet management.
"""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Path
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from tf2_ros import TransformListener, Buffer
import tf2_geometry_msgs

from enum import Enum
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple
import numpy as np
import threading
import time
import heapq


class RobotState(Enum):
    IDLE = "idle"
    NAVIGATING = "navigating"
    WAITING = "waiting"
    TASK_COMPLETE = "task_complete"
    ERROR = "error"


class TaskPriority(Enum):
    LOW = 0
    NORMAL = 1
    HIGH = 2
    URGENT = 3


@dataclass
class Task:
    id: str
    target_x: float
    target_y: float
    target_theta: float = 0.0
    task_type: str = "goto"
    priority: TaskPriority = TaskPriority.NORMAL
    assigned_robot: Optional[str] = None
    created_time: float = field(default_factory=time.time)
    
    def __lt__(self, other):
        # For priority queue - higher priority first, then earlier created
        if self.priority.value != other.priority.value:
            return self.priority.value > other.priority.value
        return self.created_time < other.created_time


@dataclass
class RobotInfo:
    name: str
    namespace: str
    state: RobotState = RobotState.IDLE
    current_pose: Optional[PoseStamped] = None
    current_task: Optional[Task] = None
    last_update: float = field(default_factory=time.time)
    velocity: Tuple[float, float] = (0.0, 0.0)


class MultiRobotCoordinator(Node):
    """
    Coordinates multiple robots for task execution.
    
    Features:
    - Task queue with priority
    - Optimal task assignment based on distance
    - Collision prediction and avoidance
    - Fleet status monitoring
    - Deadlock detection and resolution
    """
    
    def __init__(self):
        super().__init__('multi_robot_coordinator')
        
        self.callback_group = ReentrantCallbackGroup()
        
        # Parameters
        self.declare_parameter('robot_namespaces', ['robot1', 'robot2', 'robot3'])
        self.declare_parameter('collision_radius', 0.5)
        self.declare_parameter('collision_check_distance', 3.0)
        self.declare_parameter('priority_mode', 'distance')  # distance, fifo, priority
        self.declare_parameter('update_rate', 10.0)
        self.declare_parameter('deadlock_timeout', 10.0)
        
        self.robot_namespaces = self.get_parameter('robot_namespaces').value
        self.collision_radius = self.get_parameter('collision_radius').value
        self.collision_check_distance = self.get_parameter('collision_check_distance').value
        self.priority_mode = self.get_parameter('priority_mode').value
        self.update_rate = self.get_parameter('update_rate').value
        self.deadlock_timeout = self.get_parameter('deadlock_timeout').value
        
        # Robot tracking
        self.robots: Dict[str, RobotInfo] = {}
        self.robots_lock = threading.Lock()
        
        # Task management
        self.task_queue: List[Task] = []
        self.task_lock = threading.Lock()
        self.next_task_id = 0
        
        # TF for robot positions
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Navigation clients for each robot
        self.nav_clients: Dict[str, ActionClient] = {}
        self.goal_handles: Dict[str, any] = {}
        
        # Initialize robots
        for ns in self.robot_namespaces:
            self._init_robot(ns)
        
        # Publishers
        self.status_pub = self.create_publisher(
            String, '/coordinator/status', 10
        )
        
        self.markers_pub = self.create_publisher(
            MarkerArray, '/coordinator/robot_markers', 10
        )
        
        # Timers
        self.update_timer = self.create_timer(
            1.0 / self.update_rate,
            self.update_callback,
            callback_group=self.callback_group
        )
        
        self.assignment_timer = self.create_timer(
            0.5,
            self.task_assignment_callback,
            callback_group=self.callback_group
        )
        
        self.visualization_timer = self.create_timer(
            0.2,
            self.publish_visualization,
            callback_group=self.callback_group
        )
        
        self.get_logger().info(
            f"Multi-robot coordinator initialized with {len(self.robot_namespaces)} robots"
        )
    
    def _init_robot(self, namespace: str):
        """Initialize tracking for a robot."""
        self.robots[namespace] = RobotInfo(
            name=namespace,
            namespace=namespace
        )
        
        # Create navigation client
        self.nav_clients[namespace] = ActionClient(
            self,
            NavigateToPose,
            f'/{namespace}/navigate_to_pose',
            callback_group=self.callback_group
        )
        
        self.get_logger().info(f"Initialized robot: {namespace}")
    
    # ==================== Task Management ====================
    
    def add_task(
        self,
        x: float,
        y: float,
        theta: float = 0.0,
        task_type: str = "goto",
        priority: TaskPriority = TaskPriority.NORMAL,
        preferred_robot: Optional[str] = None
    ) -> str:
        """Add a task to the queue."""
        with self.task_lock:
            task_id = f"task_{self.next_task_id}"
            self.next_task_id += 1
            
            task = Task(
                id=task_id,
                target_x=x,
                target_y=y,
                target_theta=theta,
                task_type=task_type,
                priority=priority,
                assigned_robot=preferred_robot
            )
            
            heapq.heappush(self.task_queue, task)
            
            self.get_logger().info(
                f"Added task {task_id}: ({x:.2f}, {y:.2f}), "
                f"priority={priority.name}"
            )
            
            return task_id
    
    def cancel_task(self, task_id: str) -> bool:
        """Cancel a pending task."""
        with self.task_lock:
            for i, task in enumerate(self.task_queue):
                if task.id == task_id:
                    self.task_queue.pop(i)
                    heapq.heapify(self.task_queue)
                    self.get_logger().info(f"Cancelled task {task_id}")
                    return True
        
        # Check if task is currently being executed
        with self.robots_lock:
            for robot in self.robots.values():
                if robot.current_task and robot.current_task.id == task_id:
                    self._cancel_robot_navigation(robot.namespace)
                    robot.current_task = None
                    robot.state = RobotState.IDLE
                    return True
        
        return False
    
    def task_assignment_callback(self):
        """Assign pending tasks to available robots."""
        with self.task_lock:
            if not self.task_queue:
                return
        
        with self.robots_lock:
            available_robots = [
                r for r in self.robots.values()
                if r.state == RobotState.IDLE and r.current_pose is not None
            ]
        
        if not available_robots:
            return
        
        with self.task_lock:
            # Get highest priority task
            if not self.task_queue:
                return
            
            task = heapq.heappop(self.task_queue)
        
        # Find best robot for task
        best_robot = self._select_robot_for_task(task, available_robots)
        
        if best_robot:
            self._assign_task_to_robot(task, best_robot)
        else:
            # Put task back in queue
            with self.task_lock:
                heapq.heappush(self.task_queue, task)
    
    def _select_robot_for_task(
        self,
        task: Task,
        available_robots: List[RobotInfo]
    ) -> Optional[RobotInfo]:
        """Select the best robot for a task."""
        if task.assigned_robot:
            # Preferred robot specified
            for robot in available_robots:
                if robot.namespace == task.assigned_robot:
                    return robot
        
        if self.priority_mode == 'distance':
            # Assign to closest robot
            min_distance = float('inf')
            best_robot = None
            
            for robot in available_robots:
                if robot.current_pose is None:
                    continue
                
                dx = task.target_x - robot.current_pose.pose.position.x
                dy = task.target_y - robot.current_pose.pose.position.y
                distance = np.sqrt(dx*dx + dy*dy)
                
                if distance < min_distance:
                    min_distance = distance
                    best_robot = robot
            
            return best_robot
        
        elif self.priority_mode == 'fifo':
            # First available robot
            return available_robots[0] if available_robots else None
        
        else:
            # Random or round-robin
            return available_robots[0] if available_robots else None
    
    def _assign_task_to_robot(self, task: Task, robot: RobotInfo):
        """Assign a task to a robot and start navigation."""
        self.get_logger().info(
            f"Assigning task {task.id} to {robot.namespace}"
        )
        
        task.assigned_robot = robot.namespace
        
        with self.robots_lock:
            robot.current_task = task
            robot.state = RobotState.NAVIGATING
        
        # Send navigation goal
        self._send_navigation_goal(robot.namespace, task)
    
    async def _send_navigation_goal(self, namespace: str, task: Task):
        """Send navigation goal to robot."""
        client = self.nav_clients.get(namespace)
        if client is None:
            self.get_logger().error(f"No nav client for {namespace}")
            return
        
        if not client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(f"Nav server not available for {namespace}")
            return
        
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = task.target_x
        goal_msg.pose.pose.position.y = task.target_y
        goal_msg.pose.pose.orientation.z = np.sin(task.target_theta / 2)
        goal_msg.pose.pose.orientation.w = np.cos(task.target_theta / 2)
        
        future = client.send_goal_async(
            goal_msg,
            feedback_callback=lambda fb: self._nav_feedback(namespace, fb)
        )
        
        future.add_done_callback(
            lambda f: self._goal_response_callback(namespace, f)
        )
    
    def _goal_response_callback(self, namespace: str, future):
        """Handle goal acceptance/rejection."""
        goal_handle = future.result()
        
        if not goal_handle.accepted:
            self.get_logger().warn(f"Goal rejected for {namespace}")
            with self.robots_lock:
                if namespace in self.robots:
                    self.robots[namespace].state = RobotState.ERROR
            return
        
        self.goal_handles[namespace] = goal_handle
        
        # Get result
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f: self._nav_result_callback(namespace, f)
        )
    
    def _nav_result_callback(self, namespace: str, future):
        """Handle navigation completion."""
        result = future.result()
        
        with self.robots_lock:
            if namespace not in self.robots:
                return
            
            robot = self.robots[namespace]
            
            if result.status == 4:  # SUCCEEDED
                self.get_logger().info(
                    f"{namespace} completed task {robot.current_task.id}"
                )
                robot.state = RobotState.TASK_COMPLETE
            else:
                self.get_logger().warn(
                    f"{namespace} failed task with status {result.status}"
                )
                robot.state = RobotState.ERROR
            
            robot.current_task = None
            robot.state = RobotState.IDLE  # Ready for next task
    
    def _nav_feedback(self, namespace: str, feedback_msg):
        """Handle navigation feedback."""
        pass  # Could update ETA, distance remaining, etc.
    
    def _cancel_robot_navigation(self, namespace: str):
        """Cancel navigation for a robot."""
        if namespace in self.goal_handles:
            self.goal_handles[namespace].cancel_goal_async()
            del self.goal_handles[namespace]
    
    # ==================== Collision Avoidance ====================
    
    def update_callback(self):
        """Main update loop - check positions and detect collisions."""
        self._update_robot_positions()
        self._check_collisions()
        self._check_deadlocks()
        self._publish_status()
    
    def _update_robot_positions(self):
        """Update robot positions from TF."""
        with self.robots_lock:
            for namespace, robot in self.robots.items():
                try:
                    transform = self.tf_buffer.lookup_transform(
                        'map',
                        f'{namespace}/base_link',
                        rclpy.time.Time(),
                        timeout=rclpy.duration.Duration(seconds=0.1)
                    )
                    
                    pose = PoseStamped()
                    pose.header = transform.header
                    pose.pose.position.x = transform.transform.translation.x
                    pose.pose.position.y = transform.transform.translation.y
                    pose.pose.position.z = transform.transform.translation.z
                    pose.pose.orientation = transform.transform.rotation
                    
                    robot.current_pose = pose
                    robot.last_update = time.time()
                    
                except Exception as e:
                    pass  # Robot not yet available in TF
    
    def _check_collisions(self):
        """Check for potential collisions between robots."""
        with self.robots_lock:
            robots_list = list(self.robots.values())
        
        for i, robot1 in enumerate(robots_list):
            if robot1.current_pose is None:
                continue
            
            for robot2 in robots_list[i+1:]:
                if robot2.current_pose is None:
                    continue
                
                # Calculate distance
                dx = (robot1.current_pose.pose.position.x - 
                      robot2.current_pose.pose.position.x)
                dy = (robot1.current_pose.pose.position.y - 
                      robot2.current_pose.pose.position.y)
                distance = np.sqrt(dx*dx + dy*dy)
                
                if distance < self.collision_check_distance:
                    self._handle_potential_collision(robot1, robot2, distance)
    
    def _handle_potential_collision(
        self,
        robot1: RobotInfo,
        robot2: RobotInfo,
        distance: float
    ):
        """Handle potential collision between two robots."""
        if distance < self.collision_radius * 2:
            # Immediate collision risk
            self.get_logger().warn(
                f"Collision risk: {robot1.name} and {robot2.name} "
                f"(distance: {distance:.2f}m)"
            )
            
            # Stop lower priority robot
            if robot1.state == RobotState.NAVIGATING and \
               robot2.state == RobotState.NAVIGATING:
                # Compare priorities
                p1 = robot1.current_task.priority if robot1.current_task else TaskPriority.LOW
                p2 = robot2.current_task.priority if robot2.current_task else TaskPriority.LOW
                
                if p1.value >= p2.value:
                    self._pause_robot(robot2)
                else:
                    self._pause_robot(robot1)
    
    def _pause_robot(self, robot: RobotInfo):
        """Temporarily pause a robot."""
        self.get_logger().info(f"Pausing {robot.name} for collision avoidance")
        
        with self.robots_lock:
            robot.state = RobotState.WAITING
        
        # Cancel current goal
        self._cancel_robot_navigation(robot.namespace)
        
        # Re-queue the task after a delay
        if robot.current_task:
            task = robot.current_task
            robot.current_task = None
            
            # Add small delay then re-add task
            def requeue():
                time.sleep(2.0)
                with self.robots_lock:
                    robot.state = RobotState.IDLE
                self.add_task(
                    task.target_x,
                    task.target_y,
                    task.target_theta,
                    task.task_type,
                    task.priority,
                    task.assigned_robot
                )
            
            threading.Thread(target=requeue, daemon=True).start()
    
    def _check_deadlocks(self):
        """Detect and resolve deadlock situations."""
        with self.robots_lock:
            waiting_robots = [
                r for r in self.robots.values()
                if r.state == RobotState.WAITING
            ]
        
        current_time = time.time()
        
        for robot in waiting_robots:
            wait_time = current_time - robot.last_update
            
            if wait_time > self.deadlock_timeout:
                self.get_logger().warn(
                    f"Deadlock detected for {robot.name}, forcing resume"
                )
                with self.robots_lock:
                    robot.state = RobotState.IDLE
    
    # ==================== Status & Visualization ====================
    
    def _publish_status(self):
        """Publish coordinator status."""
        with self.robots_lock:
            robot_states = {r.name: r.state.value for r in self.robots.values()}
        
        with self.task_lock:
            pending_tasks = len(self.task_queue)
        
        status = String()
        status.data = f"robots={robot_states}, pending_tasks={pending_tasks}"
        self.status_pub.publish(status)
    
    def publish_visualization(self):
        """Publish robot markers for RViz."""
        markers = MarkerArray()
        
        with self.robots_lock:
            for i, (name, robot) in enumerate(self.robots.items()):
                if robot.current_pose is None:
                    continue
                
                # Robot marker
                marker = Marker()
                marker.header.frame_id = 'map'
                marker.header.stamp = self.get_clock().now().to_msg()
                marker.ns = 'robots'
                marker.id = i
                marker.type = Marker.CYLINDER
                marker.action = Marker.ADD
                
                marker.pose = robot.current_pose.pose
                marker.pose.position.z = 0.25
                
                marker.scale.x = self.collision_radius * 2
                marker.scale.y = self.collision_radius * 2
                marker.scale.z = 0.5
                
                # Color based on state
                if robot.state == RobotState.NAVIGATING:
                    marker.color.r, marker.color.g, marker.color.b = 0.0, 1.0, 0.0
                elif robot.state == RobotState.WAITING:
                    marker.color.r, marker.color.g, marker.color.b = 1.0, 1.0, 0.0
                elif robot.state == RobotState.ERROR:
                    marker.color.r, marker.color.g, marker.color.b = 1.0, 0.0, 0.0
                else:
                    marker.color.r, marker.color.g, marker.color.b = 0.5, 0.5, 0.5
                marker.color.a = 0.7
                
                markers.markers.append(marker)
                
                # Label
                label = Marker()
                label.header = marker.header
                label.ns = 'robot_labels'
                label.id = i
                label.type = Marker.TEXT_VIEW_FACING
                label.action = Marker.ADD
                label.pose = robot.current_pose.pose
                label.pose.position.z = 0.8
                label.scale.z = 0.2
                label.color.r = label.color.g = label.color.b = 1.0
                label.color.a = 1.0
                label.text = f"{name}\n{robot.state.value}"
                
                markers.markers.append(label)
        
        self.markers_pub.publish(markers)
    
    # ==================== Public API ====================
    
    def get_robot_states(self) -> Dict[str, str]:
        """Get current state of all robots."""
        with self.robots_lock:
            return {r.name: r.state.value for r in self.robots.values()}
    
    def get_pending_tasks(self) -> int:
        """Get number of pending tasks."""
        with self.task_lock:
            return len(self.task_queue)
    
    def get_robot_position(self, namespace: str) -> Optional[Tuple[float, float]]:
        """Get current position of a robot."""
        with self.robots_lock:
            if namespace in self.robots and self.robots[namespace].current_pose:
                pose = self.robots[namespace].current_pose.pose
                return (pose.position.x, pose.position.y)
        return None


def main():
    rclpy.init()
    
    coordinator = MultiRobotCoordinator()
    executor = MultiThreadedExecutor()
    executor.add_node(coordinator)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        coordinator.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
