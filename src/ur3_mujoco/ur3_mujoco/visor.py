"""Nodo visor: muestra en una ventana de MuJoCo la postura que publica /joint_states.

Es solo un ESPEJO para mirar: la física de verdad corre dentro de ros2_control
(ur3_mujoco_hardware). Por eso funciona igual con la simulación que con el robot real.
"""
import os

import mujoco
import mujoco.viewer
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class Visor(Node):

    def __init__(self):
        super().__init__('visor_mujoco')
        ur_type = self.declare_parameter('ur_type', 'ur3e').value
        ruta = os.path.join(get_package_share_directory('ur3_mujoco'), 'models', ur_type, 'scene.xml')
        self.model = mujoco.MjModel.from_xml_path(ruta)
        self.data = mujoco.MjData(self.model)
        # nombre de junta -> posición en qpos (los nombres de ROS pueden llevar tf_prefix delante)
        self.qposadr = {self.model.joint(i).name: self.model.jnt_qposadr[i] for i in range(self.model.njnt)}
        self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, qos_profile_sensor_data)
        self.create_timer(1 / 60, self.dibujar)  # 60 imágenes por segundo

    def on_joint_states(self, msg):
        for nombre, q in zip(msg.name, msg.position):
            for junta, adr in self.qposadr.items():
                if nombre.endswith(junta):
                    self.data.qpos[adr] = q

    def dibujar(self):
        if not self.viewer.is_running():
            rclpy.shutdown()
            return
        mujoco.mj_kinematics(self.model, self.data)
        self.viewer.sync()


def main(args=None):
    rclpy.init(args=args)
    nodo = Visor()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.viewer.close()
        if rclpy.ok():
            rclpy.shutdown()
