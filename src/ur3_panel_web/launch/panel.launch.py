"""Panel web para probar el brazo. Se lanza ENCIMA del driver, en otra terminal:

    # terminal 1, simulación:   ros2 launch ur3_mujoco ur3e_sim.launch.py
    # terminal 1, robot real:   ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e robot_ip:=<IP>
    # terminal 2, en los dos casos:
    ros2 launch ur3_panel_web panel.launch.py
    # y abrir http://localhost:8080 (o http://<IP del PC>:8080 desde otro ordenador)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('puerto', default_value='8080'),
        DeclareLaunchArgument('velocidad_max', default_value='45.0',
                              description='Velocidad máxima de la junta más rápida (°/s) con el deslizador al 100 %'),
        DeclareLaunchArgument('ur_type', default_value='ur3e', choices=['ur3', 'ur3e']),
        Node(package='ur3_panel_web', executable='panel', output='screen', parameters=[{
            'puerto': ParameterValue(LaunchConfiguration('puerto'), value_type=int),
            'velocidad_max': ParameterValue(LaunchConfiguration('velocidad_max'), value_type=float),
            'ur_type': LaunchConfiguration('ur_type'),
        }]),
    ])
