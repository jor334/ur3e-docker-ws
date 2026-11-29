# UR3e: simulación en MuJoCo con el driver oficial de Universal Robots

Workspace de ROS 2 **Jazzy** (Ubuntu 24.04) para el brazo **UR3e**, sin pinza por ahora.

La idea central: se usa **el driver oficial de Universal Robots** (`ur_robot_driver`) tanto en simulación
como con el robot real. Lo único que cambia es el *hardware interface* de ros2_control, el "enchufe":

```
           nodos propios / MoveIt / RViz / Foxglove        ← no saben si es simulación o real
                              │
     ur_control.launch.py  (driver oficial de UR: mismos controladores, tópicos y acciones)
                              │
                 ┌────────────┴─────────────┐
        SIMULACIÓN                         REAL
  ur3_mujoco_hardware/MujocoURSystem   ur_robot_driver/URPositionHardwareInterface
  (física de MuJoCo)                   (red → caja de control → UR3e)
```

## Estructura

```
.
├── compose.yaml                  entorno de desarrollo en Docker (opcional)
├── docker/
│   ├── Dockerfile                Ubuntu 24.04 + ROS 2 Jazzy + ros-jazzy-ur + MuJoCo
│   └── requirements.txt          MuJoCo para Python (misma versión que mujoco_vendor)
└── src/
    ├── ur3_mujoco_hardware/      C++: hardware interface de ros2_control que mueve MuJoCo
    ├── ur3_panel_web/            Python: panel web de pruebas (mover por juntas, estado de la conexión)
    └── ur3_mujoco/               Python: modelos MuJoCo, launch y herramientas
        ├── tools/generar_modelo.py        ur_description → MuJoCo (con verificación)
        ├── models/{ur3,ur3e}/             modelos generados (no se editan a mano)
        ├── launch/ur3e_sim.launch.py      simulación completa
        ├── launch/ur_rsp_mujoco.launch.py descripción oficial con el enchufe de MuJoCo
        ├── ur3_mujoco/visor.py            ventana de MuJoCo que sigue a /joint_states
        └── config/                        calibración del brazo (ur_calibration)
```

## Instalación

### Opción A: Docker (recomendada, todo el equipo con el mismo entorno)

```bash
docker compose up -d --build                 # construir la imagen y arrancar el contenedor
docker compose exec ros bash                 # terminal dentro del contenedor (repetir para más terminales)
# dentro:
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

- El repo se monta en `/ws`: el código se edita fuera con cualquier editor y se compila dentro.
- `build/`, `install/` y `log/` viven en volúmenes de Docker, no en el repo.
- El puerto **8765** (foxglove_bridge) está publicado: Foxglove se conecta a `ws://localhost:8765`.
- El puerto **8080** (panel web, `ur3_panel_web`) también: `http://localhost:8080`.
- La imagen se construye para el procesador de cada máquina (amd64 o arm64), con los mismos paquetes.

### Opción B: Ubuntu 24.04 con ROS 2 Jazzy instalado

```bash
sudo apt install ros-jazzy-ur ros-jazzy-foxglove-bridge ros-jazzy-ros2controlcli python3-pip
rosdep install --from-paths src --ignore-src -y
python3 -m pip install --user --break-system-packages -r docker/requirements.txt   # o en un venv
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Simulación

```bash
ros2 launch ur3_mujoco ur3e_sim.launch.py                    # driver de UR + MuJoCo + foxglove_bridge
ros2 launch ur3_mujoco ur3e_sim.launch.py viewer:=true        # + ventana de MuJoCo (necesita pantalla)
ros2 launch ur3_mujoco ur3e_sim.launch.py launch_rviz:=true   # + RViz (necesita pantalla)
```

Mover el brazo con la misma acción que usa MoveIt (y que acepta el robot real):
```bash
ros2 action send_goal /scaled_joint_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_1_joint, wrist_2_joint, wrist_3_joint],
    points: [{positions: [0.5, -1.2, 1.0, -1.57, -1.57, 0.0], time_from_start: {sec: 3}}]}}"
```

Para explorar:
```bash
ros2 control list_hardware_components    # ur3_mujoco_hardware/MujocoURSystem
ros2 control list_controllers            # los mismos controladores que con el robot real
ros2 topic echo /joint_states            # las juntas van en orden alfabético
ros2 topic echo /force_torque_sensor_broadcaster/wrench
```

Velocidad directa (como `speedj`):
```bash
ros2 control switch_controllers --deactivate scaled_joint_trajectory_controller --activate forward_velocity_controller
ros2 topic pub -r 50 /forward_velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.2, 0, 0, 0, 0, 0]}"
```
⚠️ `forward_velocity_controller` **mantiene la última velocidad recibida** hasta que llega otra, también
con el robot real. Para parar hay que mandar ceros.

### Visualización

- **Foxglove** (cualquier sistema): conectar a `ws://localhost:8765`. El panel 3D dibuja el robot con
  `/robot_description` y `/tf`.
- **Ventana de MuJoCo:** `viewer:=true` con pantalla, o cualquier cliente del puerto 8765 que lea
  `/joint_states`.

## Panel web de pruebas (`ur3_panel_web`)

Página web para mover el brazo y comprobar la conexión, **la misma en simulación y con el robot real**
(solo habla con el driver de UR). Se lanza encima del driver, en otra terminal:

```bash
ros2 launch ur3_mujoco ur3e_sim.launch.py          # terminal 1, simulación
# terminal 1, robot real:  ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e robot_ip:=<IP>
ros2 launch ur3_panel_web panel.launch.py          # terminal 2; abrir http://localhost:8080
ros2 launch ur3_panel_web panel.launch.py velocidad_max:=20   # más lento (°/s con el deslizador al 100 %)
```

| Parte del panel | Qué hace |
|---|---|
| Insignia arriba | `SIMULACIÓN · MuJoCo` o `ROBOT REAL` (según el enchufe que ha cargado ros2_control) |
| **PARAR** (o tecla Esc) | Cancela el movimiento: el controlador para y mantiene la postura |
| Mover por juntas | Objetivo por junta (deslizador, número o −/+), **Comprobar** y **Mover**. Grados, como la tablet |
| Posturas | Predefinidas en `config/posturas.yaml`; las propias se guardan en el navegador |
| Conexión | Lista de comprobaciones: driver, hardware, `/joint_states` (Hz), controlador, modo del robot, seguridad, programa External Control, velocidad de la tablet |
| Robot real | Botones del dashboard de UR: encender, liberar frenos, Play, desbloquear parada de protección… (solo con el robot real y la tablet en modo Remoto) |
| Herramienta (TCP) | Pose de `tool0` en el marco `base`, en mm y vector de rotación: **los mismos números que la tablet**. Sirve para comprobar que ROS y el robot coinciden |

Protecciones antes de mover:
- **Choques**: el camino (línea recta en ángulos de junta) se recorre grado a grado con el modelo MuJoCo
  (`comprobador.py`): sin choques del brazo consigo mismo ni a menos de 2 cm de la superficie de la base.
  Solo geometría, así que vale también para el robot real. No conoce otros objetos de la mesa.
- **Límites de junta** y **velocidad**: la junta que más se mueve no pasa de `velocidad_max` (45 °/s) por el
  porcentaje elegido (30 % por defecto). El deslizador de la tablet limita además por encima.
- **Robot real**: no se mueve si la seguridad no es NORMAL, el robot no está en RUNNING o el programa
  External Control no está en marcha.

Cómo está hecho: `ur3_panel_web/panel.py` es a la vez nodo de ROS y servidor web (biblioteca estándar de
Python). La página (`web/`) no usa librerías de internet; recibe el estado por *Server-Sent Events*
(`/api/estado`, 10 veces por segundo) y manda órdenes con `POST /api/mover`, `/api/parar`... El movimiento es
una meta de la acción `/scaled_joint_trajectory_controller/follow_joint_trajectory` con un solo punto
(velocidad y aceleración cero al final, así el controlador interpola suave).

## El hardware interface de MuJoCo (`ur3_mujoco_hardware`)

Hereda del robot falso oficial de ros2_control (`mock_components/GenericSystem`), el mismo que usa el driver
con `use_mock_hardware:=true`. Ese robot falso ya cubre todas las interfaces del UR sin física (GPIO de modo
del robot, E/S, payload, speed scaling…). Encima, el enchufe añade la física:

| Interfaz | Simulación |
|---|---|
| juntas: posición, velocidad, esfuerzo | salen de MuJoCo |
| órdenes de posición (trayectorias) | referencia del servo, como `servoj` |
| órdenes de velocidad (`forward_velocity_controller`) | se integran a posición, como `speedj` |
| órdenes de par (`forward_effort_controller`) | par directo, con compensación de gravedad |
| `tcp_fts_sensor` (fuerza/par) | sensor en la brida, expresado en `tool0` como el driver real (**signo por validar con el robot**) |
| `tcp_pose` | pose de `tool0` respecto a `base`, como el driver real |
| `speed_scaling` | sigue a `set_speed_slider`, como el deslizador de la tablet |

La física avanza dentro del bucle de ros2_control: 2 ms por ciclo a 500 Hz, la frecuencia del UR e-Series.

**¿Por qué no `mujoco_ros2_control`?** Probado con `ros-jazzy-mujoco-ros2-control` 0.1.2: no exporta las
interfaces GPIO que declara la descripción del UR, ni acepta órdenes de velocidad o par con servos de
posición. ros2_control lo rechaza ("Discrepancy between robot description file (urdf) and actually exported
HW interfaces") y el controller manager no arranca.

## El modelo MuJoCo

Generado por `tools/generar_modelo.py` desde `ur_description`, el mismo paquete que usa el driver real.

| Aspecto | Origen | Verificado |
|---|---|---|
| Cinemática (DH) | oficial UR | coincide con el URDF y con la tabla DH publicada por UR (error < 1e-9 m) |
| Masas, centros de masa, inercias | oficial UR (`physical_parameters.yaml`) | masa total: UR3 10,63 kg, UR3e 10,80 kg |
| Límites de posición y par por junta | oficial UR (`joint_limits.yaml`) | |
| Mallas visuales y colores | oficial UR (DAE → OBJ por material) | |
| Mallas de colisión | oficial UR (STL) | sin contactos internos en `home` ni `zero` |
| Control interno del UR | **emulado**: servo de posición + compensación de gravedad, con el límite de par real | |
| Sensor de fuerza/par en la brida | **emulado** (solo UR3e): mide solo lo que cuelga de la brida | 0 sin herramienta |
| Inercia de rotor (armature) y rigidez del servo | **estimado**: UR no lo publica | |

- La masa de la base (2 kg) la marca UR como *"might be incorrect"*. No afecta, porque la base no se mueve.
- Las inercias del UR3 CB3 son aproximaciones con cilindros (así vienen de UR). Las del UR3e son las del CAD.
- **Versión de MuJoCo:** la del paquete `mujoco_vendor` (3.12.0), que es la que usa el hardware interface.
  `docker/requirements.txt` fija la misma versión para Python, así el generador y los visores ven la misma
  física.

Regenerar (al cambiar el generador, actualizar `ur_description` o usar una calibración):
```bash
python3 src/ur3_mujoco/tools/generar_modelo.py --ur-type ur3e
```

### Calibración del brazo

Cada UR sale de fábrica con su propia calibración cinemática. Con el robot conectado:
```bash
ros2 launch ur_calibration calibration_correction.launch.py robot_ip:=<IP> \
  target_filename:=$PWD/src/ur3_mujoco/config/ur3e_calibracion.yaml
python3 src/ur3_mujoco/tools/generar_modelo.py --ur-type ur3e \
  --kinematics src/ur3_mujoco/config/ur3e_calibracion.yaml
```
El mismo YAML se usa en la simulación (`kinematics_params_file:=...`) y en el driver real.
