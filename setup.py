from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'nav2_detector'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        # Config files
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.lua')),
        # World files
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf') + glob('worlds/*.world')),
        # URDF files
        (os.path.join('share', package_name, 'urdf'),
            glob('urdf/*.xacro') + glob('urdf/*.urdf')),
        # Map files
        (os.path.join('share', package_name, 'maps'),
            glob('maps/*.yaml') + glob('maps/*.pgm')),
        # RViz configs
        (os.path.join('share', package_name, 'rviz'),
            glob('rviz/*.rviz')),
        # Model files
        (os.path.join('share', package_name, 'models'),
            glob('models/*.pt') + glob('models/*.onnx')),
        # Params
        (os.path.join('share', package_name, 'params'),
            glob('params/*.yaml')),
    ],
    install_requires=[
        'setuptools',
        'ultralytics>=8.0.0',
        'opencv-python>=4.5.0',
        'numpy>=1.20.0',
    ],
    zip_safe=True,
    maintainer='Nicanor',
    maintainer_email='nicanor@example.com',
    description='Nav2 + Object Detection for ROS2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'detector_node = nav2_detector.detector_node:main',
            'nav2_client = nav2_detector.nav2_client:main',
            'coordinator = nav2_detector.coordinator:main',
            'send_goal = nav2_detector.scripts.send_goal:main',
            'detection_costmap_layer = nav2_detector.detection_costmap_layer:main',
        ],
    },
)
