# UR3 con ROS 2: simulación en MuJoCo y robot real con el mismo driver

Workspace de ROS 2 **Jazzy** (Ubuntu 24.04) para el brazo **UR3** (CB3), sin pinza por ahora.
También sirve para el UR3e con `ur_type:=ur3e`.

Se usa **el driver oficial de Universal Robots** (`ur_robot_driver`, paquete `ros-jazzy-ur`) tanto en
simulación como con el robot real. Lo único que cambia es el *hardware interface* de ros2_control, el "enchufe":

```
     panel web / mover / MoveIt / RViz / Foxglove     ← no saben si es simulación o real
                              │  tópicos y acciones de ROS
     ur_control.launch.py  (driver oficial de UR: mismos controladores, tópicos y acciones)
                              │  ros2_control: 125 Hz (UR3) o 500 Hz (UR3e)
                 ┌────────────┴─────────────┐
        SIMULACIÓN                         REAL
  ur3_mujoco_hardware/MujocoURSystem   ur_robot_driver/URPositionHardwareInterface
  (física de MuJoCo)                   (red → caja de control → brazo)
```

## Estructura

```
.
├── compose.yaml                  entorno en Docker (Mac, Windows o Linux)
├── docker/
│   ├── Dockerfile                Ubuntu 24.04 + ROS 2 Jazzy + ros-jazzy-ur + MuJoCo
│   └── requirements.txt          MuJoCo para Python (misma versión que mujoco_vendor)
└── src/
    ├── ur3_mujoco_hardware/      C++: el enchufe de ros2_control que mueve MuJoCo
    ├── ur3_panel_web/            Python: panel web de pruebas (mover por juntas, estado de la conexión)
    └── ur3_mujoco/               Python: modelos MuJoCo, launch y herramientas
        ├── launch/ur3_sim.launch.py      simulación completa
        ├── launch/ur_rsp_mujoco.launch.py descripción oficial con el enchufe de MuJoCo
        ├── ur3_mujoco/mover.py            mover el brazo a una postura (sim o real)
        ├── ur3_mujoco/visor.py            ventana de MuJoCo que sigue a /joint_states
        ├── models/{ur3,ur3e}/             modelos generados (no se editan a mano)
        └── tools/generar_modelo.py        ur_description → MuJoCo (con verificación)
```

## Instalar y compilar

### Opción A: Docker (Mac, o cualquiera que quiera el mismo entorno)

```bash
docker compose up -d --build                 # construir la imagen y arrancar el contenedor
docker compose exec ros bash                 # terminal dentro (repetir para más terminales)
# dentro:
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

- El repo se monta en `/ws`: el código se edita fuera y se compila dentro.
- `build/`, `install/` y `log/` viven en volúmenes de Docker, no en el repo.
- Puerto **8765**: Foxglove se conecta a `ws://localhost:8765`.
- Puerto **8080**: el panel web, `http://localhost:8080`.
- Puertos **50001–50004**: los usa el robot real para conectarse de vuelta al driver.
- En Docker no hay ventanas: para ver el robot, Foxglove.

### Opción B: Ubuntu 24.04 nativo (Linux o WSL en Windows)

```bash
sudo apt update && sudo apt upgrade          
sudo apt install ros-jazzy-ur ros-jazzy-foxglove-bridge ros-jazzy-ros2controlcli python3-pip
rosdep install --from-paths src --ignore-src -y
python3 -m pip install --user --break-system-packages -r docker/requirements.txt
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

⚠️ Si se instala `ros-jazzy-ur` sin actualizar el resto de ROS, el controlador de trayectorias se cae al
arrancar con `can't compare times with different time sources`. La solución es `sudo apt upgrade` y
recompilar (`rm -rf build install log` y `colcon build ...`).

**Compilar** = `colcon build` en la raíz del repo. Compila los dos paquetes de `src/` y deja el
resultado en `install/`. Después, en cada terminal nueva: `source install/setup.bash`.
Hay que recompilar al cambiar C++ (`ur3_mujoco_hardware`) o `setup.py`; los `.py` no, gracias a
`--symlink-install`.

## Simulación

```bash
ros2 launch ur3_mujoco ur3_sim.launch.py viewer:=true        # driver de UR + MuJoCo + ventana de MuJoCo
ros2 launch ur3_mujoco ur3_sim.launch.py launch_rviz:=true   # con RViz en vez de la ventana
ros2 launch ur3_mujoco ur3_sim.launch.py                     # sin ventanas (Docker): ver con Foxglove
ros2 launch ur3_mujoco ur3_sim.launch.py ur_type:=ur3e       # el UR3e en vez del UR3
```

### Panel web (`ur3_panel_web`)

Página para mover el brazo y ver el estado de la conexión, **la misma en simulación y con el robot real**
(solo habla con el driver de UR). Se lanza encima del driver, en otra terminal:

```bash
source install/setup.bash
ros2 launch ur3_panel_web panel.launch.py          # y abrir http://localhost:8080
ros2 launch ur3_panel_web panel.launch.py velocidad_max:=20   # más lento (°/s con el deslizador al 100 %)
```

| Parte del panel | Qué hace |
|---|---|
| Insignia arriba | `SIMULACIÓN · MuJoCo` o `ROBOT REAL` (según el enchufe que ha cargado ros2_control) |
| **PARAR** (o tecla Esc) | Cancela el movimiento: el controlador para y mantiene la postura |
| Mover por juntas | Objetivo por junta (deslizador, número o −/+), **Comprobar** y **Mover**. Grados, como la tablet |
| Posturas | Predefinidas en `config/posturas.yaml`; las propias se guardan en el navegador |
| Conexión | Driver, hardware, `/joint_states` (Hz), controlador, modo del robot, seguridad, programa External Control, velocidad de la tablet |
| Robot real | Botones del dashboard de UR: encender, liberar frenos, Play, desbloquear parada de protección… |
| Herramienta (TCP) | Pose de `tool0` en el marco `base`, en mm y vector de rotación: **los mismos números que la tablet** |

Antes de mover comprueba con el modelo MuJoCo que el camino no choca (el brazo consigo mismo o a menos
de 2 cm de la mesa), los límites de junta y la velocidad; con el robot real, además, que la seguridad
sea NORMAL, el robot esté en RUNNING y el programa External Control en marcha.

### Desde la terminal

Mover el brazo a una postura:

```bash
ros2 run ur3_mujoco mover home                   # posturas: home, delante, izquierda, derecha, recogido
ros2 run ur3_mujoco mover 0 -90 90 -90 -90 0     # seis ángulos en grados, como la tablet
ros2 run ur3_mujoco mover delante --segundos 8   # más lento
```

`mover` manda una meta a `/scaled_joint_trajectory_controller/follow_joint_trajectory`, la misma acción
que usa MoveIt y que acepta el robot real. Ctrl+C cancela el movimiento. **No comprueba choques.**

## Robot real

Cómo se conecta al robot sin esos scripts

Los scripts solo hacían más cómodo lo que el driver oficial de UR ya hace solo. La conexión real es así:

1. Tu PC y el robot en la misma red. Conecta el cable a la red del laboratorio y comprueba:

ping <IP del robot>

La IP del robot está en la tablet: Configurar robot → Red.

2. En la tablet, en la configuración del URCap External Control: pon la IP de tu PC y el puerto 50002. Luego carga el programa ExternalControl. En el UR3 de la generación anterior (CB3), además, deshabilita EtherNet/IP en la pestaña Instalación.

3. Lanzar el driver (terminal 1):

ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3 robot_ip:=<IP del robot> launch_rviz:=true

4. Dar Play en la tablet. En la terminal debe aparecer Robot connected to reverse interface.

5. El panel (terminal 2):

ros2 launch ur3_panel_web panel.launch.py

Abre http://localhost:8080: la insignia dice ROBOT REAL y lo mueves igual que en la simulación.

Qué pasa por dentro: la conexión va en los dos sentidos.

Tu PC → robot: el driver se conecta al robot para leer su estado (puerto 30004) y darle órdenes (29999).
Robot → tu PC: al darle Play, el programa ExternalControl se conecta de vuelta a tu PC por los puertos 50001–50004. Por ese canal recibe 125 veces por segundo a dónde mover cada junta.

Por eso la tablet necesita la IP de tu PC. Y por eso, si usas Docker en el Mac, añades reverse_ip:=<IP de tu Mac> al comando del paso 3: dentro de Docker el driver no conoce la IP real del Mac, y los puertos 50001–50004 de compose.yaml dejan pasar esa conexión de vuelta.

Al lanzar el driver sin la calibración del brazo, la posición que calcula ROS puede diferir unos milímetros de la que muestra la tablet. Para probar que se conecta y se mueve no importa.

## Flujo de una orden: del panel al brazo

```
┌────────────┐  POST /api/mover          ┌────────────┐
│ panel.html │  {6 ángulos, velocidad}   │  panel.py  │  revisa choques, límites y estado
│ (panel.js) │ ────────── HTTP ────────► │ (nodo ROS) │  calcula la duración
└────────────┘                           └─────┬──────┘
      ▲  estado 10 veces/s (HTTP)              │ ACCIÓN de ROS: follow_joint_trajectory
      │                                        │ "ve a estos 6 ángulos en X s"
      │                                        │ (aceptar · cancelar · resultado final)
      │                                        ▼
      │          ┌──────────────── ros2_control_node ───────────────────────────────┐
      │          │  (ros2_control = el MARCO: reloj de 8 ms + ranuras + variables)  │
      │          │                                                                  │
      │          │   CONTROLADOR  scaled_joint_trajectory_controller  (de UR)       │
      │          │     · calcula la curva suave de A a B (una vez)                  │
      │          │     · cada 8 ms: "ahora el codo en 47,3°" → variable de orden    │
      │          │     · vigila que el brazo siga la curva → resultado final        │
      │          │                    │                  ▲                          │
      │          │       escribe orden│                  │lee estado                │
      │          │                    ▼                  │                          │
      │          │      variables (interfaces): elbow_joint/position, ...           │
      │          │                    │                  ▲                          │
      │          │             write()│                  │read()                    │
      │          │                    ▼                  │                          │
      │          │   ENCHUFE (hardware interface) = el que TRADUCE                  │
      │          │     ├─ REAL:   URPositionHardwareInterface (driver de UR)        │
      │          │     │          ángulos → red (50001) → External Control → servoj │
      │          │     │          estado  ← red (30004, RTDE)                       │
      │          │     └─ SIMULACIÓN: MujocoURSystem (TU código C++)                │
      │          │                ángulos → motores de MuJoCo → física 8 ms         │
      │          └────────────────────────────────┬─────────────────────────────────┘
      │                                           │ joint_state_broadcaster
      │                                           ▼
      └──────────────────── /joint_states (tópico, 125 Hz): los ángulos reales
                            lo leen panel.py, robot_state_publisher (/tf), RViz, visor
```
