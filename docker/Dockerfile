# Entorno común del equipo: Ubuntu 24.04 + ROS 2 Jazzy + driver de Universal Robots + MuJoCo.
#
# Es una receta: cada máquina construye la imagen para su propio procesador (amd64 o arm64),
# con los mismos paquetes y versiones.
FROM ros:jazzy-ros-base

ARG DEBIAN_FRONTEND=noninteractive

# Paquetes binarios de ROS (los mismos que instalaría cualquiera en Ubuntu con apt)
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      python3-colcon-common-extensions \
      python3-pip \
      ros-jazzy-ur \
      ros-jazzy-foxglove-bridge \
      ros-jazzy-ros2controlcli \
    && rm -rf /var/lib/apt/lists/*

# Dependencias declaradas en los package.xml del workspace (rosdep las resuelve)
COPY src/ur3_mujoco/package.xml /tmp/rosdep/ur3_mujoco/package.xml
COPY src/ur3_mujoco_hardware/package.xml /tmp/rosdep/ur3_mujoco_hardware/package.xml
COPY src/ur3_panel_web/package.xml /tmp/rosdep/ur3_panel_web/package.xml
RUN apt-get update && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths /tmp/rosdep --ignore-src -y --rosdistro jazzy \
    && rm -rf /var/lib/apt/lists/* /tmp/rosdep

# Python de MuJoCo: para el generador del modelo y el visor. Misma versión que mujoco_vendor (la del enchufe).
COPY docker/requirements.txt /tmp/requirements.txt
RUN pip3 install --no-cache-dir --break-system-packages -r /tmp/requirements.txt

# Usuario normal (uid 1000, el habitual en Ubuntu) para que los archivos creados en el repo no sean de root
USER ubuntu
WORKDIR /ws
RUN mkdir -p /ws/build /ws/install /ws/log \
    && echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc \
    && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> ~/.bashrc

CMD ["sleep", "infinity"]
