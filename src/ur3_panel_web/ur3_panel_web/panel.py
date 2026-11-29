"""Panel web para probar el brazo UR: el mismo en simulación (MuJoCo) y con el robot real.

    ros2 launch ur3_panel_web panel.launch.py        # y abrir http://localhost:8080 en el navegador

Cómo está hecho:

    navegador (web/index.html + panel.js + panel.css)
        │  HTTP: GET /api/estado (flujo continuo, 10 veces por segundo)
        │        POST /api/mover, /api/parar, /api/comprobar, /api/dashboard/<botón>
        ▼
    este programa: servidor web + nodo de ROS 2 ("panel_web")
        │  ROS: lee /joint_states, el modo del robot, los controladores...
        │       manda la postura objetivo a la acción del controlador de trayectorias
        ▼
    driver de UR → enchufe de ros2_control → MuJoCo  o  el robot real

El navegador no habla ROS: solo le pide cosas a este nodo, que es quien habla con ROS. Así la página no
necesita librerías de internet (en el laboratorio del robot puede no haber conexión).
"""
import json
import math
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from ur_dashboard_msgs.msg import RobotMode, SafetyMode

from ur3_panel_web.comprobador import Comprobador

JUNTAS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
NOMBRES = ['Base', 'Hombro', 'Codo', 'Muñeca 1', 'Muñeca 2', 'Muñeca 3']  # como en la tablet
CONTROLADOR = 'scaled_joint_trajectory_controller'  # el que usan MoveIt y el driver por defecto

# Botones del robot real: servicios del "dashboard" de UR (solo existen con el robot real, no en simulación)
DASHBOARD = {
    'encender': '/dashboard_client/power_on',
    'frenos': '/dashboard_client/brake_release',
    'play': '/dashboard_client/play',
    'parar_programa': '/dashboard_client/stop',
    'desbloquear': '/dashboard_client/unlock_protective_stop',
    'cerrar_aviso': '/dashboard_client/close_popup',
    'apagar': '/dashboard_client/power_off',
}

def _constantes(clase):
    """Nombres de las constantes de un mensaje: {7: 'RUNNING', ...}."""
    return {v: k for k, v in vars(clase).items() if k.isupper() and isinstance(v, int)}


MODO_ROBOT = _constantes(RobotMode)
MODO_SEGURIDAD = _constantes(SafetyMode)
ERROR_TRAYECTORIA = _constantes(FollowJointTrajectory.Result)

# Durabilidad TRANSIENT_LOCAL: el driver solo publica el modo del robot cuando cambia; así recibimos el último
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Panel(Node):

    def __init__(self):
        super().__init__('panel_web')
        self.puerto = self.declare_parameter('puerto', 8080).value
        self.velocidad_max = self.declare_parameter('velocidad_max', 45.0).value  # °/s en la junta más rápida
        ur_type = self.declare_parameter('ur_type', 'ur3e').value
        margen = self.declare_parameter('margen_suelo', 0.02).value               # m

        compartido = get_package_share_directory('ur3_panel_web')
        self.carpeta_web = os.path.join(compartido, 'web')
        with open(os.path.join(compartido, 'config', 'posturas.yaml')) as f:
            self.posturas = yaml.safe_load(f)['posturas']
        modelo = os.path.join(get_package_share_directory('ur3_mujoco'), 'models', ur_type, 'scene.xml')
        self.comprobador = Comprobador(modelo, JUNTAS, margen)

        # Todo lo que se sabe del robot. Lo escriben los callbacks de ROS y lo lee el servidor web
        # (otro hilo), así que se protege con un candado.
        self.candado = threading.Lock()
        self.q = {}                     # junta -> ángulo (rad)
        self.t_q = 0.0                  # cuándo llegó el último /joint_states (time.monotonic)
        self.n_q, self.hz_q = 0, 0.0    # mensajes contados y frecuencia medida
        self.modo_robot = self.modo_seguridad = self.programa = self.velocidad_tablet = None
        self.controladores = {}         # nombre -> 'active' / 'inactive'
        self.hardware = []              # [{'nombre', 'plugin', 'estado'}]
        self.t_cm = 0.0                 # última respuesta del controller_manager
        self.movimiento = None          # {'handle', 'inicio', 'duracion', 'objetivo'}
        self.registro = deque(maxlen=60)
        self.n_registro = 0

        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        self.create_subscription(RobotMode, '/io_and_status_controller/robot_mode',
                                 lambda m: setattr(self, 'modo_robot', m.mode), LATCHED)
        self.create_subscription(SafetyMode, '/io_and_status_controller/safety_mode',
                                 lambda m: setattr(self, 'modo_seguridad', m.mode), LATCHED)
        self.create_subscription(Bool, '/io_and_status_controller/robot_program_running',
                                 lambda m: setattr(self, 'programa', m.data), LATCHED)
        self.create_subscription(Float64, '/speed_scaling_state_broadcaster/speed_scaling',
                                 lambda m: setattr(self, 'velocidad_tablet', m.data), LATCHED)
        self.cli_controladores = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.cli_hardware = self.create_client(ListHardwareComponents,
                                               '/controller_manager/list_hardware_components')
        self.cli_dashboard = {k: self.create_client(Trigger, s) for k, s in DASHBOARD.items()}
        self.accion = ActionClient(self, FollowJointTrajectory, f'/{CONTROLADOR}/follow_joint_trajectory')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(1.0, self.sondear)

    # ------------------------------------------------------------------ lo que llega de ROS
    def on_joint_states(self, msg):
        with self.candado:
            self.q.update(zip(msg.name, msg.position))
            self.t_q = time.monotonic()
            self.n_q += 1

    def sondear(self):
        """Cada segundo: frecuencia de /joint_states y preguntar al controller_manager cómo está."""
        with self.candado:
            self.hz_q, self.n_q = self.n_q, 0
        if self.cli_controladores.service_is_ready():
            self.cli_controladores.call_async(ListControllers.Request()).add_done_callback(self.on_controladores)
        if self.cli_hardware.service_is_ready():
            self.cli_hardware.call_async(ListHardwareComponents.Request()).add_done_callback(self.on_hardware)

    def on_controladores(self, futuro):
        r = futuro.result()
        if r is not None:
            with self.candado:
                self.controladores = {c.name: c.state for c in r.controller}
                self.t_cm = time.monotonic()

    def on_hardware(self, futuro):
        r = futuro.result()
        if r is not None:
            with self.candado:
                self.hardware = [{'nombre': c.name, 'plugin': c.plugin_name or c.type, 'estado': c.state.label}
                                 for c in r.component]

    # ------------------------------------------------------------------ estado para la web
    def tipo_robot(self):
        """'simulacion', 'real', 'falso' (use_mock_hardware sin MuJoCo) o None (sin driver)."""
        plugins = ' '.join(h['plugin'] for h in self.hardware)
        if 'MujocoURSystem' in plugins:
            return 'simulacion'
        if 'URPositionHardwareInterface' in plugins:
            return 'real'
        if 'GenericSystem' in plugins:
            return 'falso'
        return None

    def tcp(self):
        """Pose de tool0 en el marco 'base' de UR: los mismos números que la tablet (mm y vector de rotación)."""
        try:
            t = self.tf_buffer.lookup_transform('base', 'tool0', Time()).transform
        except TransformException:
            return None
        q = t.rotation
        if q.w < 0:  # mismo giro, cuaternión con w >= 0
            q.x, q.y, q.z, q.w = -q.x, -q.y, -q.z, -q.w
        angulo = 2 * math.acos(min(1.0, q.w))
        s = math.sin(angulo / 2)
        eje = (q.x / s, q.y / s, q.z / s) if s > 1e-9 else (0.0, 0.0, 0.0)
        return {'xyz': [1000 * t.translation.x, 1000 * t.translation.y, 1000 * t.translation.z],
                'rv': [angulo * e for e in eje]}

    def instantanea(self):
        ahora = time.monotonic()
        with self.candado:
            posiciones = [math.degrees(self.q[n]) for n in JUNTAS] if all(n in self.q for n in JUNTAS) else None
            mov = None
            if self.movimiento:
                hecho = (ahora - self.movimiento['inicio']) / self.movimiento['duracion']
                mov = {'progreso': min(hecho, 1.0), 'duracion': self.movimiento['duracion']}
            return {
                'tipo': self.tipo_robot(),
                'driver': ahora - self.t_cm < 3.0,
                'hardware': self.hardware,
                'joint_states': {'hz': self.hz_q, 'edad': ahora - self.t_q if self.t_q else None},
                'controlador': self.controladores.get(CONTROLADOR),
                'controladores_activos': sorted(k for k, v in self.controladores.items() if v == 'active'),
                'modo_robot': MODO_ROBOT.get(self.modo_robot) if self.modo_robot is not None else None,
                'modo_seguridad': (MODO_SEGURIDAD.get(self.modo_seguridad)
                                   if self.modo_seguridad is not None else None),
                'programa': self.programa,
                'velocidad_tablet': self.velocidad_tablet,
                'dashboard': self.cli_dashboard['encender'].service_is_ready(),
                'posiciones': posiciones,
                'tcp': self.tcp(),
                'movimiento': mov,
                'registro': list(self.registro)[-30:],
            }

    def config(self):
        juntas = [{'nombre': nombre, 'ros': ros, 'min': math.degrees(lo), 'max': math.degrees(hi)}
                  for nombre, ros, (lo, hi) in zip(NOMBRES, JUNTAS, self.comprobador.limites)]
        return {'juntas': juntas, 'posturas': self.posturas, 'velocidad_max': self.velocidad_max}

    def anotar(self, texto, nivel='info'):
        """Mensaje para el registro de la web (y para el log de ROS)."""
        # (en rclpy cada línea de log tiene un nivel fijo: warn e info tienen que ir en líneas distintas)
        if nivel == 'error':
            self.get_logger().warn(texto)
        else:
            self.get_logger().info(texto)
        with self.candado:
            self.n_registro += 1
            self.registro.append({'id': self.n_registro, 'hora': time.strftime('%H:%M:%S'),
                                  'nivel': nivel, 'texto': texto})

    # ------------------------------------------------------------------ órdenes desde la web
    def preparar(self, grados, fraccion):
        """Comprueba que se puede mover a `grados`. Devuelve (error, objetivo_rad, duración_s)."""
        if not isinstance(grados, list) or len(grados) != 6:
            return 'hacen falta 6 ángulos', None, None
        objetivo = [math.radians(float(g)) for g in grados]
        with self.candado:
            if self.t_q == 0.0 or time.monotonic() - self.t_q > 1.0:
                return 'no llegan /joint_states: ¿está arrancado el driver?', None, None
            actual = [self.q[n] for n in JUNTAS]
            ocupado = self.movimiento is not None
            controlador = self.controladores.get(CONTROLADOR)
        if ocupado:
            return 'el brazo ya se está moviendo (PARAR primero)', None, None
        if controlador != 'active':
            return (f'el controlador {CONTROLADOR} no está activo ({controlador or "no existe"}). '
                    'Actívalo con: ros2 control switch_controllers --activate ' + CONTROLADOR), None, None
        if self.tipo_robot() == 'real':
            if self.modo_seguridad != SafetyMode.NORMAL:
                return f'modo de seguridad {MODO_SEGURIDAD.get(self.modo_seguridad)}: revisa la tablet', None, None
            if self.modo_robot != RobotMode.RUNNING:
                return f'el robot está en {MODO_ROBOT.get(self.modo_robot)}: enciéndelo y libera frenos', None, None
            if not self.programa:
                return 'el programa External Control no está en marcha: dale Play', None, None
        choque = self.comprobador.comprobar(actual, objetivo)
        if choque:
            return choque, None, None
        mayor = max(abs(b - a) for a, b in zip(actual, objetivo))
        velocidad = math.radians(self.velocidad_max) * min(max(float(fraccion), 0.05), 1.0)
        # el controlador interpola con un polinomio de grado 5: el pico de velocidad es 1.875 veces la media
        duracion = max(1.0, 1.875 * mayor / velocidad)
        return '', objetivo, duracion

    def comprobar(self, grados, fraccion):
        error, _, duracion = self.preparar(grados, fraccion)
        return (False, error) if error else (True, f'Sin choques. El movimiento duraría {duracion:.1f} s')

    def mover(self, grados, fraccion):
        error, objetivo, duracion = self.preparar(grados, fraccion)
        if error:
            self.anotar(f'No se mueve: {error}', 'error')
            return False, error
        if not self.accion.server_is_ready():
            return False, f'la acción de {CONTROLADOR} no responde'
        punto = JointTrajectoryPoint(positions=objetivo, velocities=[0.0] * 6, accelerations=[0.0] * 6,
                                     time_from_start=Duration(seconds=duracion).to_msg())
        meta = FollowJointTrajectory.Goal()
        meta.trajectory.joint_names = JUNTAS
        meta.trajectory.points = [punto]

        listo = threading.Event()
        futuro = self.accion.send_goal_async(meta)
        futuro.add_done_callback(lambda _: listo.set())
        if not listo.wait(3.0) or not futuro.result().accepted:
            self.anotar('El controlador rechazó el movimiento', 'error')
            return False, 'el controlador rechazó el movimiento'
        handle = futuro.result()
        with self.candado:
            self.movimiento = {'handle': handle, 'inicio': time.monotonic(), 'duracion': duracion}
        handle.get_result_async().add_done_callback(self.on_terminado)
        texto = ', '.join(f'{g:.0f}' for g in grados)
        self.anotar(f'Moviendo a [{texto}]° en {duracion:.1f} s')
        return True, f'Moviendo ({duracion:.1f} s)'

    def on_terminado(self, futuro):
        r = futuro.result()
        with self.candado:
            self.movimiento = None
        if r.status == GoalStatus.STATUS_CANCELED:
            self.anotar('Parado', 'aviso')
        elif r.status == GoalStatus.STATUS_SUCCEEDED and r.result.error_code == 0:
            self.anotar('Movimiento terminado', 'ok')
        else:
            codigo = ERROR_TRAYECTORIA.get(r.result.error_code, r.result.error_code)
            self.anotar(f'Movimiento fallido: {codigo} {r.result.error_string}', 'error')

    def parar(self):
        with self.candado:
            mov = self.movimiento
        if not mov:
            return False, 'no se está moviendo'
        # cancelar la meta: el controlador de trayectorias para y mantiene la postura donde esté
        mov['handle'].cancel_goal_async()
        return True, 'Parando'

    def dashboard(self, boton):
        cliente = self.cli_dashboard.get(boton)
        if cliente is None:
            return False, f'botón desconocido: {boton}'
        if not cliente.service_is_ready():
            return False, 'no hay dashboard: solo existe con el robot real'
        listo = threading.Event()
        futuro = cliente.call_async(Trigger.Request())
        futuro.add_done_callback(lambda _: listo.set())
        if not listo.wait(10.0):
            return False, 'el robot no responde'
        r = futuro.result()
        self.anotar(f'Dashboard {boton}: {r.message}', 'ok' if r.success else 'error')
        return r.success, r.message


# ---------------------------------------------------------------------- servidor web
def crear_servidor(panel):
    tipos = {'.html': 'text/html', '.css': 'text/css', '.js': 'text/javascript'}

    class Peticion(BaseHTTPRequestHandler):

        def log_message(self, *args):  # sin una línea por petición en la terminal
            pass

        def responder(self, codigo, cuerpo, tipo='application/json'):
            datos = cuerpo if isinstance(cuerpo, bytes) else json.dumps(cuerpo, ensure_ascii=False).encode()
            self.send_response(codigo)
            self.send_header('Content-Type', f'{tipo}; charset=utf-8')
            self.send_header('Content-Length', str(len(datos)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(datos)

        def do_GET(self):
            if self.path == '/api/estado':
                return self.flujo_estado()
            if self.path == '/api/config':
                return self.responder(200, panel.config())
            nombre = 'index.html' if self.path == '/' else self.path.lstrip('/')
            # solo los archivos de la carpeta web, nada de rutas con '..'
            if nombre not in os.listdir(panel.carpeta_web):
                return self.responder(404, {'error': 'no existe'})
            with open(os.path.join(panel.carpeta_web, nombre), 'rb') as f:
                self.responder(200, f.read(), tipos.get(os.path.splitext(nombre)[1], 'text/plain'))

        def flujo_estado(self):
            """Server-Sent Events: la conexión se queda abierta y se envía el estado 10 veces por segundo."""
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            try:
                while rclpy.ok():
                    datos = json.dumps(panel.instantanea(), ensure_ascii=False)
                    self.wfile.write(f'data: {datos}\n\n'.encode())
                    self.wfile.flush()
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError):
                pass  # se cerró la pestaña

        def do_POST(self):
            largo = int(self.headers.get('Content-Length', 0))
            try:
                datos = json.loads(self.rfile.read(largo) or b'{}')
            except json.JSONDecodeError:
                return self.responder(400, {'ok': False, 'mensaje': 'JSON mal formado'})
            if self.path == '/api/mover':
                ok, mensaje = panel.mover(datos.get('grados'), datos.get('velocidad', 0.3))
            elif self.path == '/api/comprobar':
                ok, mensaje = panel.comprobar(datos.get('grados'), datos.get('velocidad', 0.3))
            elif self.path == '/api/parar':
                ok, mensaje = panel.parar()
            elif self.path.startswith('/api/dashboard/'):
                ok, mensaje = panel.dashboard(self.path.rsplit('/', 1)[1])
            else:
                return self.responder(404, {'ok': False, 'mensaje': 'no existe'})
            self.responder(200, {'ok': ok, 'mensaje': mensaje})

    servidor = ThreadingHTTPServer(('0.0.0.0', panel.puerto), Peticion)
    servidor.daemon_threads = True
    return servidor


def main(args=None):
    rclpy.init(args=args)
    panel = Panel()
    # ROS en un hilo aparte. Las esperas (aceptar un movimiento, respuesta del dashboard) ocurren en los
    # hilos del servidor web, así que a ROS le basta un hilo. El ejecutor multihilo de rclpy es más lento:
    # con él solo se procesaban ~60 de los ~500 /joint_states por segundo.
    ejecutor = SingleThreadedExecutor()
    ejecutor.add_node(panel)
    threading.Thread(target=ejecutor.spin, daemon=True).start()

    servidor = crear_servidor(panel)
    panel.anotar(f'Panel en http://localhost:{panel.puerto}')
    try:
        servidor.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        servidor.server_close()
        panel.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
