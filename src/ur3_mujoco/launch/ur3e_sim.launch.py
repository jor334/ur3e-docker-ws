"""UR3e simulado en MuJoCo con el driver OFICIAL de Universal Robots.

    ros2 launch ur3_mujoco ur3e_sim.launch.py                    # simulación + foxglove_bridge
    ros2 launch ur3_mujoco ur3e_sim.launch.py viewer:=true        # + ventana de MuJoCo (necesita pantalla)
    ros2 launch ur3_mujoco ur3e_sim.launch.py launch_rviz:=true   # + RViz (necesita pantalla)

Es el mismo ur_control.launch.py que se usa con el robot real (mismos controladores, tópicos y
acciones); lo único distinto es el "enchufe" de ros2_control, que en vez de hablar con el robot por
la red mueve la física de MuJoCo. Ver ur_rsp_mujoco.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource, PythonLaunchDescriptionSource)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ur_robot_driver'), 'launch', 'ur_control.launch.py')),
        launch_arguments={
            'ur_type': LaunchConfiguration('ur_type'),
            'robot_ip': '0.0.0.0',  # no se usa: no hay robot real
            'use_mock_hardware': 'true',  # desactiva lo que habla con el robot real (dashboard, etc.)
            'launch_rviz': LaunchConfiguration('launch_rviz'),
            'initial_joint_controller': LaunchConfiguration('initial_joint_controller'),
            # el primer arranque (cargar mallas, generar la descripción) puede tardar más de los 10 s por defecto
            'controller_spawner_timeout': '60',
            'description_launchfile': os.path.join(
                get_package_share_directory('ur3_mujoco'), 'launch', 'ur_rsp_mujoco.launch.py'),
        }.items(),
    )
    foxglove = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(
            get_package_share_directory('foxglove_bridge'), 'launch', 'foxglove_bridge_launch.xml')),
        condition=IfCondition(LaunchConfiguration('foxglove')),
    )
    visor = Node(package='ur3_mujoco', executable='visor', output='screen',
                 parameters=[{'ur_type': LaunchConfiguration('ur_type')}],
                 condition=IfCondition(LaunchConfiguration('viewer')))
    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur3e', choices=['ur3', 'ur3e']),
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        DeclareLaunchArgument('viewer', default_value='false', description='Ventana de MuJoCo'),
        DeclareLaunchArgument('foxglove', default_value='true',
                              description='foxglove_bridge en el puerto 8765'),
        DeclareLaunchArgument('initial_joint_controller', default_value='scaled_joint_trajectory_controller'),
        DeclareLaunchArgument('kinematics_params_file', default_value=''),
        driver,
        foxglove,
        visor,
    ])
