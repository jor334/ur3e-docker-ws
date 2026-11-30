"""Mueve el brazo a una postura, igual en simulación que con el robot real.

    ros2 run ur3_mujoco mover home                      # postura con nombre (ver POSTURAS)
    ros2 run ur3_mujoco mover 0 -90 90 -90 -90 0        # seis ángulos en grados, como la tablet
    ros2 run ur3_mujoco mover delante --segundos 6      # más lento

Manda una meta a la acción /scaled_joint_trajectory_controller/follow_joint_trajectory, la misma
que usa MoveIt y que acepta el driver real. No comprueba choques: con el robot real, mirar antes la
postura en la simulación.
"""
import argparse
import math

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint

ACCION = '/scaled_joint_trajectory_controller/follow_joint_trajectory'
JUNTAS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

# Grados, en el orden de JUNTAS: [base, hombro, codo, muñeca 1, muñeca 2, muñeca 3]
POSTURAS = {
    'home': [0, -90, 0, -90, 0, 0],
    'delante': [0, -90, 90, -90, -90, 0],
    'izquierda': [90, -90, 90, -90, -90, 0],
    'derecha': [-90, -90, 90, -90, -90, 0],
    'recogido': [0, -120, 120, -90, -90, 0],
}


def main(args=None):
    parser = argparse.ArgumentParser(description='Mueve el UR a una postura')
    parser.add_argument('postura', nargs='+',
                        help=f'nombre ({", ".join(POSTURAS)}) o seis ángulos en grados')
    parser.add_argument('--segundos', type=float, default=4.0, help='duración del movimiento')
    opciones = parser.parse_args(rclpy.utilities.remove_ros_args(args)[1:])

    if len(opciones.postura) == 1 and opciones.postura[0] in POSTURAS:
        grados = POSTURAS[opciones.postura[0]]
    elif len(opciones.postura) == 6:
        grados = [float(g) for g in opciones.postura]
    else:
        parser.error('da un nombre de postura o exactamente seis ángulos')

    rclpy.init(args=args)
    nodo = rclpy.create_node('mover')
    cliente = ActionClient(nodo, FollowJointTrajectory, ACCION)
    if not cliente.wait_for_server(timeout_sec=10.0):
        nodo.get_logger().error(f'No responde {ACCION}: ¿está lanzado el driver (simulación o real)?')
        rclpy.shutdown()
        raise SystemExit(1)

    punto = JointTrajectoryPoint()
    punto.positions = [math.radians(g) for g in grados]
    punto.velocities = [0.0] * 6  # termina quieto: el controlador interpola suave
    segundos = int(opciones.segundos)
    punto.time_from_start = Duration(sec=segundos, nanosec=int((opciones.segundos - segundos) * 1e9))
    meta = FollowJointTrajectory.Goal()
    meta.trajectory.joint_names = JUNTAS
    meta.trajectory.points = [punto]

    nodo.get_logger().info(f'Moviendo a {grados} grados en {opciones.segundos} s')
    futuro = cliente.send_goal_async(meta)
    rclpy.spin_until_future_complete(nodo, futuro)
    manejador = futuro.result()
    if not manejador.accepted:
        nodo.get_logger().error('El controlador rechazó la meta')
        rclpy.shutdown()
        raise SystemExit(1)
    resultado = manejador.get_result_async()
    try:
        rclpy.spin_until_future_complete(nodo, resultado)
    except KeyboardInterrupt:  # Ctrl+C: cancelar y que el brazo se quede donde está
        rclpy.spin_until_future_complete(nodo, manejador.cancel_goal_async())
        nodo.get_logger().warn('Movimiento cancelado')
        rclpy.shutdown()
        return
    codigo = resultado.result().result.error_code
    if codigo == FollowJointTrajectory.Result.SUCCESSFUL:
        nodo.get_logger().info('Listo')
    else:
        nodo.get_logger().error(f'Falló: {resultado.result().result.error_string} (código {codigo})')
    rclpy.shutdown()
