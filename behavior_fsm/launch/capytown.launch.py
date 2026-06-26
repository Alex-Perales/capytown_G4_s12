"""
capytown.launch.py
------------------
Lanzamiento COMPLETO del reto (Parte A + Parte B + metricas):
    - box_detector   (censo de cajas)            Parte A
    - metrics_logger (VP/FP/FN -> metricas csv)   Parte A
    - behavior_fsm   (guardian reactivo)          Parte B
    - wall_follower  (centrado lateral, opcional)

Pre-requisito: el driver del LiDAR (/scan) y la odometria/IMU (/odom) ya deben
estar corriendo via yahboomcar_bringup. Ver INSTRUCCIONES_VNC.md.

    ros2 launch behavior_fsm capytown.launch.py
    ros2 launch behavior_fsm capytown.launch.py usar_wall_follower:=true
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_det = os.path.join(
        get_package_share_directory('box_detector'), 'config', 'params.yaml')
    params_fsm = os.path.join(
        get_package_share_directory('behavior_fsm'), 'config', 'params.yaml')

    usar_wf = LaunchConfiguration('usar_wall_follower')
    arg_wf = DeclareLaunchArgument(
        'usar_wall_follower', default_value='false',
        description='Lanzar wall_follower para centrado lateral en CRUCERO.')

    detector = Node(
        package='box_detector', executable='box_detector',
        name='box_detector', output='screen', parameters=[params_det])

    metrics = Node(
        package='box_detector', executable='metrics_logger',
        name='metrics_logger', output='screen', parameters=[params_det])

    guardian = Node(
        package='behavior_fsm', executable='behavior_fsm',
        name='behavior_fsm', output='screen', parameters=[params_fsm])

    wall = Node(
        package='behavior_fsm', executable='wall_follower',
        name='wall_follower', output='screen', parameters=[params_fsm],
        condition=IfCondition(usar_wf))

    return LaunchDescription([arg_wf, detector, metrics, guardian, wall])
