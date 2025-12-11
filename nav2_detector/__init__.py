# Nav2 Detector Package
# Complete Nav2 + Object Detection system for ROS2

from .nav2_client import Nav2DetectionClient, NavigationState, NavigationResult
from .coordinator import MultiRobotCoordinator, RobotState, Task, TaskPriority

__all__ = [
    'Nav2DetectionClient',
    'NavigationState', 
    'NavigationResult',
    'MultiRobotCoordinator',
    'RobotState',
    'Task',
    'TaskPriority'
]

__version__ = '1.0.0'
