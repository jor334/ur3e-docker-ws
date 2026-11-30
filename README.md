# UR3e con ROS 2: simulación en MuJoCo y robot real con el mismo driver

Workspace de ROS 2 **Jazzy** (Ubuntu 24.04) para el brazo **UR3e**, sin pinza por ahora.

Se usa **el driver oficial de Universal Robots** (`ur_robot_driver`, paquete `ros-jazzy-ur`) tanto en
simulación como con el robot real. Lo único que cambia es el *hardware interface* de ros2_control, el "enchufe":

```
          tus nodos / mover / MoveIt / RViz / Foxglove     ← no saben si es simulación o real
                              │  tópicos y acciones de ROS
     ur_control.launch.py  (driver oficial de UR: mismos controladores, tópicos y acciones)
                              │  ros2_control, 500 Hz
                 ┌────────────┴─────────────┐
        SIMULACIÓN                         REAL
  ur3_mujoco_hardware/MujocoURSystem   ur_robot_driver/URPositionHardwareInterface
  (física de MuJoCo)                   (red → caja de control → UR3e)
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
    └── ur3_mujoco/               Python: modelos MuJoCo, launch y herramientas
        ├── launch/ur3e_sim.launch.py      simulación completa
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
- Puertos **50001–50004**: los usa el robot real para conectarse de vuelta al driver.
- En Docker no hay ventanas: para ver el robot, Foxglove.

### Opción B: Ubuntu 24.04 nativo (Linux o WSL en Windows)

```bash
sudo apt update && sudo apt upgrade          # IMPORTANTE: todo ROS en la misma versión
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
ros2 launch ur3_mujoco ur3e_sim.launch.py viewer:=true        # driver de UR + MuJoCo + ventana de MuJoCo
ros2 launch ur3_mujoco ur3e_sim.launch.py launch_rviz:=true   # con RViz en vez de la ventana
ros2 launch ur3_mujoco ur3e_sim.launch.py                     # sin ventanas (Docker): ver con Foxglove
```

En otra terminal, mover el brazo:

```bash
ros2 run ur3_mujoco mover home                   # posturas: home, delante, izquierda, derecha, recogido
ros2 run ur3_mujoco mover 0 -90 90 -90 -90 0     # seis ángulos en grados, como la tablet
ros2 run ur3_mujoco mover delante --segundos 8   # más lento
```

`mover` manda una meta a `/scaled_joint_trajectory_controller/follow_joint_trajectory`, la misma acción
que usa MoveIt y que acepta el robot real. Ctrl+C cancela el movimiento. **No comprueba choques.**

## Robot real

Antes, en la tablet del UR3e:
1. Instalar el URCap **External Control** y, en su configuración, poner la **IP de tu PC** (Host IP) y el puerto 50002.
2. Crear un programa con el nodo External Control.
3. Poner la tablet en modo **Remoto** (o darle Play al programa a mano).

En tu PC: IP fija en la misma red que el robot, y comprobar `ping <IP del robot>`.

```bash
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e robot_ip:=<IP del robot> \
  reverse_ip:=<IP de tu PC> launch_rviz:=true
ros2 run ur3_mujoco mover home --segundos 10     # en otra terminal; despacio la primera vez
```

- `reverse_ip` es la IP **de tu PC en la red del robot** (en Docker, la del Mac o Windows, no la del
  contenedor). El robot se conecta de vuelta a ella por los puertos 50001–50004.
- Con Linux nativo no hace falta `reverse_ip`: el driver la detecta solo.
- Probar primero cada postura en simulación.

## Cómo funciona

### Nodos y tópicos principales

| Qué | Nombre | Para qué |
|---|---|---|
| Estado de las juntas | `/joint_states` (500 Hz) | posición, velocidad y esfuerzo de cada junta |
| Mover por trayectoria | acción `/scaled_joint_trajectory_controller/follow_joint_trajectory` | lo que usan `mover` y MoveIt |
| Descripción del robot | `/robot_description` | el URDF; RViz y Foxglove dibujan el robot con él |
| Transformaciones | `/tf`, `/tf_static` | dónde está cada eslabón (de `robot_state_publisher`) |
| Fuerza en la brida | `/force_torque_sensor_broadcaster/wrench` | sensor de fuerza/par del UR3e |
| Velocidad del robot | `/speed_scaling_state_broadcaster/speed_scaling` | el deslizador de la tablet |

Para explorar:
```bash
ros2 node list
ros2 topic list
ros2 control list_controllers            # los mismos controladores que con el robot real
ros2 control list_hardware_components    # en simulación: ur3_mujoco_hardware/MujocoURSystem
ros2 topic echo /joint_states            # las juntas van en orden alfabético
```

### El camino de una orden

1. `mover` (o MoveIt) manda una **trayectoria** a la acción del `scaled_joint_trajectory_controller`.
2. El controlador, dentro de `ros2_control_node`, calcula 500 veces por segundo la posición que debe tener
   cada junta y la escribe en la interfaz de órdenes `position`.
3. El **enchufe** la recoge:
   - en simulación, `MujocoURSystem` la usa como referencia del servo de cada junta y avanza la física de
     MuJoCo 2 ms;
   - con el robot real, el driver la manda por la red a la caja de control.
4. El enchufe devuelve la posición real de las juntas, `joint_state_broadcaster` la publica en
   `/joint_states` y `robot_state_publisher` la convierte en `/tf`.

### El enchufe de MuJoCo (`ur3_mujoco_hardware`)

`ur_rsp_mujoco.launch.py` genera la descripción oficial del UR con `use_mock_hardware:=true` y cambia
una sola línea: el robot falso oficial (`mock_components/GenericSystem`) por
`ur3_mujoco_hardware/MujocoURSystem`, que hereda de él y añade la física. Así el driver de UR arranca
igual que siempre, con todos sus controladores.

| Interfaz | En simulación |
|---|---|
| juntas: posición, velocidad, esfuerzo | salen de MuJoCo |
| órdenes de posición (trayectorias) | referencia del servo, como `servoj` |
| órdenes de velocidad (`forward_velocity_controller`) | se integran a posición, como `speedj` |
| órdenes de par (`forward_effort_controller`) | par directo, con compensación de gravedad |
| `tcp_fts_sensor` (fuerza/par) | sensor en la brida, en `tool0` (**signo por validar con el robot**) |
| `tcp_pose` | pose de `tool0` respecto a `base` |
| `speed_scaling` | sigue a `set_speed_slider`, como el deslizador de la tablet |

**¿Por qué no `mujoco_ros2_control`?** Con `ros-jazzy-mujoco-ros2-control` 0.1.2 no exporta las
interfaces GPIO que declara la descripción del UR y ros2_control no arranca.

La ventana de MuJoCo (`visor.py`, con `viewer:=true`) es solo un **espejo**: dibuja lo que llega por
`/joint_states`. La física de verdad corre dentro de `ros2_control_node`. Por eso el visor también sirve
con el robot real.

### El modelo MuJoCo

Generado por `tools/generar_modelo.py` desde `ur_description`, el mismo paquete que usa el driver real.

| Aspecto | Origen |
|---|---|
| Cinemática, masas, inercias, límites | oficiales de UR (verificado contra el URDF y la tabla DH) |
| Mallas visuales y de colisión | oficiales de UR |
| Control interno del UR | **emulado**: servo de posición + compensación de gravedad, con el par máximo real |
| Sensor de fuerza/par | **emulado** (solo UR3e) |
| Inercia de rotor y rigidez del servo | **estimadas**: UR no las publica |

MuJoCo es la versión de `mujoco_vendor` (3.12.0); `docker/requirements.txt` fija la misma para Python.

Regenerar (al actualizar `ur_description` o con una calibración):
```bash
python3 src/ur3_mujoco/tools/generar_modelo.py --ur-type ur3e
```

Calibración de tu brazo (con el robot conectado):
```bash
ros2 launch ur_calibration calibration_correction.launch.py robot_ip:=<IP> \
  target_filename:=$PWD/src/ur3_mujoco/config/ur3e_calibracion.yaml
python3 src/ur3_mujoco/tools/generar_modelo.py --ur-type ur3e \
  --kinematics src/ur3_mujoco/config/ur3e_calibracion.yaml
```
El mismo YAML se usa en la simulación (`kinematics_params_file:=...`) y en el driver real.
