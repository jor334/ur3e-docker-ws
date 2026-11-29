"""robot_state_publisher con la descripción OFICIAL del driver de UR, enchufada a MuJoCo.

ur_control.launch.py (del driver de UR) incluye este archivo a través de su argumento
`description_launchfile`. Genera exactamente la misma descripción que con `use_mock_hardware:=true`
y solo cambia el "enchufe" de ros2_control: el robot falso oficial (mock_components/GenericSystem)
pasa a ser ur3_mujoco_hardware/MujocoURSystem, que hereda de él y añade la física de MuJoCo.
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ENCHUFE_MOCK = '<plugin>mock_components/GenericSystem</plugin>'


def generar(context):
    ur_type = LaunchConfiguration('ur_type').perform(context)
    kinematics = LaunchConfiguration('kinematics_params_file').perform(context)

    argumentos = {'ur_type': ur_type, 'name': ur_type, 'robot_ip': '0.0.0.0', 'use_mock_hardware': 'true'}
    if kinematics:  # calibración de tu brazo (ur_calibration); debe coincidir con la del modelo MuJoCo
        argumentos['kinematics_params'] = os.path.expanduser(kinematics)
    descripcion = os.path.join(get_package_share_directory('ur_robot_driver'), 'urdf', 'ur.urdf.xacro')
    urdf = xacro.process_file(descripcion, mappings=argumentos).toxml()

    modelo = os.path.join(get_package_share_directory('ur3_mujoco'), 'models', ur_type, 'scene.xml')
    if ENCHUFE_MOCK not in urdf:
        raise RuntimeError('La descripción de UR ya no usa mock_components/GenericSystem: revisar este launch')
    urdf = urdf.replace(ENCHUFE_MOCK, '<plugin>ur3_mujoco_hardware/MujocoURSystem</plugin>'
                                      f'<param name="mujoco_model">{modelo}</param>')

    return [Node(package='robot_state_publisher', executable='robot_state_publisher', output='both',
                 parameters=[{'robot_description': urdf}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur3e'),
        DeclareLaunchArgument('kinematics_params_file', default_value='',
                              description='YAML de calibración (vacío = cinemática nominal de UR)'),
        OpaqueFunction(function=generar),
    ])
