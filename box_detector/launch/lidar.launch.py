"""
lidar.launch.py
---------------
Lanza SOLO la Parte A (censo) + el logger de metricas.
Sirve para verificar que /scan y /odom llegan y que el censo funciona,
sin la FSM de reaccion.

Pre-requisito: el driver del LiDAR y la odometria/IMU ya deben estar corriendo
(yahboomcar_bringup). Ver INSTRUCCIONES_VNC.md.

    ros2 launch box_detector lidar.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('box_detector'), 'config', 'params.yaml')

    detector = Node(
        package='box_detector',
        executable='box_detector',
        name='box_detector',
        output='screen',
        parameters=[params],
    )

    metrics = Node(
        package='box_detector',
        executable='metrics_logger',
        name='metrics_logger',
        output='screen',
        parameters=[params],
    )

    return LaunchDescription([
        detector,
        metrics,
    ])
