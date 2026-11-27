# Milo (AndesRobot) — ROS 2 Humble + Gazebo Classic 11 sobre Ubuntu 22.04 (jammy)
#
# Un Dockerfile es la "receta" de la imagen: cada instrucción (FROM, RUN, COPY...) crea una capa.
# Docker guarda las capas en caché: si una línea no cambia, la reutiliza y no la vuelve a hacer.
# Por eso lo pesado (instalar paquetes) va primero y lo que cambia seguido va al final.
# (Los comentarios no cuentan para la caché: agregarlos no obliga a reconstruir.)

# Imagen base oficial de Open Robotics: Ubuntu 22.04 + ROS 2 Humble + RViz y herramientas de escritorio.
# El "@sha256:..." (digest) fija la versión exacta: el nombre humble-desktop apunta a lo último que
# publiquen, y si cambia, Docker rehace toda la imagen. Este digest es la versión del 10-09-2026.
# Para subirla: docker buildx imagetools inspect osrf/ros:humble-desktop, y volver a probar todo.
FROM osrf/ros:humble-desktop@sha256:fb07245b32187d74350be25323d8ad2f8ca5c25c325759911a1eff2267a49c1e

# ARG = variables que solo existen mientras se construye la imagen.
# compose.yaml les pasa tu UID/GID reales (de lib.sh) para crear un usuario igual al tuyo.
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000
# ENV = variable que queda en la imagen. "noninteractive" evita que apt haga preguntas
# (por ejemplo la zona horaria) y se quede esperando una respuesta que nadie va a dar.
ENV DEBIAN_FRONTEND=noninteractive

# Instalar todos los paquetes de ROS y herramientas. Las líneas que terminan en "\" son una sola
# instrucción partida en varias líneas. "&&" = hacer lo siguiente solo si lo anterior funcionó.
#   gazebo-ros-pkgs        Gazebo Classic 11 + plugins ROS (diff drive, lidar, IMU simulados)
#   xacro                  procesa los .xacro del URDF (macros, variables, includes)
#   robot-state-publisher  publica los TF del robot a partir del URDF + /joint_states
#   joint-state-publisher(-gui)  posiciones de articulaciones (con sliders) para display.launch.py
#   rviz2                  visualizador 3D
#   slam-toolbox           SLAM 2D: arma el mapa con el lidar + odometría
#   nav2-map-server        map_saver_cli: guarda el mapa en .pgm + .yaml
#   laser-filters          filtra el scan del C1 (saca la columna del robot)
#   teleop-twist-keyboard  manejar con el teclado
#   ros2-control / ros2-controllers  controller_manager + diff_drive_controller (Milo físico)
#                          y joint_trajectory_controller (brazo en simulación)
#   gazebo-ros2-control    ros2_control dentro de Gazebo: mueve el brazo simulado (andesrobot_arm)
#   libboost-system-dev    librería que usa el driver del hoverboard para el puerto serie
#   git                    para clonar el driver del lidar
#   colcon                 la herramienta que compila el workspace
#   mesa-utils             glxinfo (diagnóstico de GPU: ./sim.sh gpu)
#   sudo, bash-completion, nano: comodidades dentro del contenedor
# "--no-install-recommends" = solo lo necesario (imagen más chica).
# "rm -rf /var/lib/apt/lists/*" borra los índices de apt descargados (no se necesitan después).
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-gazebo-ros-pkgs \
      ros-humble-xacro \
      ros-humble-robot-state-publisher \
      ros-humble-joint-state-publisher \
      ros-humble-joint-state-publisher-gui \
      ros-humble-rviz2 \
      ros-humble-slam-toolbox \
      ros-humble-nav2-map-server \
      ros-humble-laser-filters \
      ros-humble-teleop-twist-keyboard \
      ros-humble-ros2-control \
      ros-humble-ros2-controllers \
      ros-humble-gazebo-ros2-control \
      libboost-system-dev \
      git \
      python3-colcon-common-extensions \
      mesa-utils \
      sudo bash-completion nano \
    && rm -rf /var/lib/apt/lists/*

# Navegación autónoma (Nav2) — capa aparte para no rehacer la de arriba (la más pesada).
#   navigation2            AMCL, planner, controller (DWB), behaviors, bt_navigator, smoother...
#   nav2-bringup           árboles de comportamiento por defecto y ejemplos
#   nav2-simple-commander  API Python (BasicNavigator) que usa "ir_a"
#   twist-mux              elige entre teclado y Nav2 antes del filtro de seguridad
#   python3-scipy/pil      solo para regenerar la casa (tools/gen_casa_robocup.py)
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-navigation2 \
      ros-humble-nav2-bringup \
      ros-humble-nav2-simple-commander \
      ros-humble-twist-mux \
      python3-scipy python3-pil \
    && rm -rf /var/lib/apt/lists/*

# vcstool: descarga varios repositorios a la vez a partir de un archivo .repos.
# Va en un RUN aparte para no invalidar la caché del apt-get grande de arriba.
RUN apt-get update && apt-get install -y --no-install-recommends python3-vcstool \
    && rm -rf /var/lib/apt/lists/*

# MoveIt 2: planificación del brazo con revisión de choques (paquete andesrobot_moveit_config).
#   moveit                  move_group (el planificador), OMPL, cinemática KDL, escena de
#                           planificación y los paneles de RViz
#   moveit-ros-perception   el OctoMap: convierte la nube de la cámara en obstáculos (no viene
#                           con el metapaquete moveit)
#   moveit-setup-assistant  el asistente gráfico y "collisions_updater", que calcula qué pares de
#                           piezas nunca chocan (para el SRDF)
#   moveit-configs-utils    MoveItConfigsBuilder, con el que el launch arma los parámetros
#   pick-ik                 solver de cinemática inversa alternativo a KDL (arm_sim ik:=pick_ik);
#                           TRAC-IK no tiene paquete para Humble
# También en un RUN aparte: así agregar MoveIt no obliga a reinstalar todo lo de arriba.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-moveit \
      ros-humble-moveit-ros-perception \
      ros-humble-moveit-setup-assistant \
      ros-humble-moveit-configs-utils \
      ros-humble-pick-ik \
    && rm -rf /var/lib/apt/lists/*

# Drivers externos (por ahora el del RPLIDAR C1 de Slamtec), listados con su versión exacta en
# milo.repos: así todos los PCs compilan exactamente lo mismo, y las versiones se cambian en un
# solo archivo. El driver del hoverboard NO va ahí: vive en ros2_ws/src/drivers con la
# calibración de Milo.
# Pasos: copiar milo.repos a la imagen, descargar los repos en /opt/milo_drivers/src, cargar ROS
# ("." = source en sh), compilarlos en modo Release (optimizado) y borrar los temporales.
# Queda instalado en /opt/milo_drivers/install (entrypoint.sh y .bashrc lo cargan).
COPY milo.repos /opt/milo_drivers/milo.repos
RUN mkdir -p /opt/milo_drivers/src && cd /opt/milo_drivers \
 && vcs import src < milo.repos \
 && . /opt/ros/humble/setup.sh \
 && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && rm -rf build log

# Visión con YOLO (Ultralytics, PyTorch con CUDA): detectar y segmentar la manija de la puerta
# con la cámara de la pinza. Con pip (no hay paquetes de apt). Cuidados, todos medidos:
#   - "numpy<2": ROS Humble (cv_bridge, rclpy) está compilado con numpy 1.x; numpy 2 lo rompe.
#   - El orden importa: ultralytics se instala con el pip de Ubuntu (22.0), que sí puede
#     reemplazar paquetes de apt como sympy; el pip nuevo se niega ("distutils installed").
#     Después se actualiza pip solo para CLIP: el pip 22.0 no lee su pyproject.toml y lo instala
#     vacío ("UNKNOWN").
#   - CLIP de Ultralytics: lo necesita YOLOE para recibir las clases como texto ("door handle").
#   - setuptools: pip instala uno nuevo (>= 80) que colcon no acepta, y al desinstalarlo se
#     lleva también el del sistema; por eso se reinstala python3-setuptools de apt al final.
#   - Versiones exactas: "-c requisitos_vision.txt" (ahí se explica por qué); CLIP y pip, aquí.
# Pesa varios GB (PyTorch con CUDA): va en su propia capa, después de lo de ROS.
COPY requisitos_vision.txt /opt/milo_drivers/
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip \
 && python3 -m pip install --no-cache-dir -c /opt/milo_drivers/requisitos_vision.txt "numpy<2" ultralytics \
 && python3 -m pip install --no-cache-dir pip==26.2.2 \
 && python3 -m pip install --no-cache-dir -c /opt/milo_drivers/requisitos_vision.txt \
      "git+https://github.com/ultralytics/CLIP.git@7ffa84b3bfa40c42ecc1c77147a855e69cb2dd40" \
 && (python3 -m pip uninstall -y setuptools || true) \
 && apt-get install -y --no-install-recommends --reinstall python3-setuptools python3-pkg-resources \
 && rm -rf /var/lib/apt/lists/*

# Driver de la cámara Orbbec Gemini Plus de la pinza (versión exacta en camara.repos). Va después
# de YOLO para que cambiar de versión no obligue a reinstalar PyTorch. Se suma a /opt/milo_drivers,
# junto al driver del lidar.
# Pasos: instalar la dependencia que falta en la imagen (image_publisher), descargar el driver,
# aplicarle el parche (parches/orbbec_camera_v1.2.9.patch, corrige tres fallas medidas con la cámara
# real: ver el README de esa carpeta), compilar solo ese driver y borrar los temporales.
COPY camara.repos parches/orbbec_camera_v1.2.9.patch /opt/milo_drivers/
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-image-publisher \
 && rm -rf /var/lib/apt/lists/* \
 && cd /opt/milo_drivers \
 && vcs import src < camara.repos \
 && git -C src/OrbbecSDK_ROS2 apply /opt/milo_drivers/orbbec_camera_v1.2.9.patch \
 && . /opt/ros/humble/setup.sh \
 && colcon build --packages-up-to orbbec_camera --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && rm -rf build log

# pyserial (python3-serial): lo usan los dos drivers del equipo que hablan por puerto serie con
# "import serial": hoverboard_bridge (ruedas; ros2_ws/src/externos/milo_base_driver) y brazo_driver
# (brazo con control de Xbox; ros2_ws/src/drivers/brazo_driver). Nuestro brazo_real_node no lo
# necesita (abre el puerto con termios). Va en una capa propia al FINAL, después de YOLO y de la
# cámara, para que agregarlo no obligue a reinstalar PyTorch ni a recompilar los drivers: al
# reconstruir la imagen (./robot.sh imagen) solo se rehacen esta capa y las de abajo, que son rápidas.
RUN apt-get update && apt-get install -y --no-install-recommends python3-serial \
 && rm -rf /var/lib/apt/lists/*

# Usuario con tu mismo UID/GID (los archivos de build no quedan de root en tu PC)
# 1) Si ya existe un grupo con tu GID, se renombra a "ros"; si no, se crea.
# 2) Si ya existe un usuario con tu UID (la imagen base a veces trae uno), se renombra a "ros" y
#    se le cambia el home a /home/ros; si no, se crea con bash como terminal.
# 3) Se agrega a los grupos: video (GPU), sudo (administrador) y dialout (puertos serie /dev/tty*).
# 4) sudo sin contraseña dentro del contenedor (solo dentro del contenedor, no en tu PC).
RUN if getent group ${USER_GID} >/dev/null; then \
        groupmod -n ${USERNAME} $(getent group ${USER_GID} | cut -d: -f1); \
    else groupadd --gid ${USER_GID} ${USERNAME}; fi \
 && if getent passwd ${USER_UID} >/dev/null; then \
        usermod -l ${USERNAME} -d /home/${USERNAME} -m $(getent passwd ${USER_UID} | cut -d: -f1); \
    else useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME}; fi \
 && usermod -aG video,sudo,dialout ${USERNAME} \
 && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME}

# Copiar el script de arranque a la imagen y darle permiso de ejecución.
COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

# Desde aquí todo corre como el usuario "ros" (no root), parado en /ros2_ws
# (que compose.yaml conecta con milo_ws/ros2_ws de tu PC).
USER ${USERNAME}
WORKDIR /ros2_ws

# Configurar ~/.bashrc del usuario: cada terminal nueva dentro del contenedor carga ROS, Gazebo,
# el driver del lidar y nuestro workspace (si ya está compilado), y tiene dos atajos:
#   cb      = compilar el workspace y recargarlo
#   teleop  = teclado que publica en /cmd_vel_teleop (pasa por el filtro de seguridad)
# ~/.gazebo se crea vacía para que el volumen gazebo_cache quede con dueño "ros".
# ~/.sudo_as_admin_successful apaga el aviso "To run a command as administrator..." que Ubuntu
# muestra en cada terminal: para decidir si mostrarlo corre "groups", que además se quejaba
# ("groups: cannot find name for group ID 110") por el grupo de la GPU del PC, que el contenedor
# recibe solo por número (group_add de compose.yaml).
RUN mkdir -p ~/.gazebo && touch ~/.sudo_as_admin_successful \
 && echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc \
 && echo 'source /usr/share/gazebo/setup.sh' >> ~/.bashrc \
 && echo 'source /opt/milo_drivers/install/setup.bash' >> ~/.bashrc \
 && echo '[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash' >> ~/.bashrc \
 && echo "alias cb='cd /ros2_ws && colcon build --symlink-install && source install/setup.bash'" >> ~/.bashrc \
 && echo "alias teleop='ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_teleop'" >> ~/.bashrc

# Al arrancar el contenedor: correr entrypoint.sh (carga ROS) y después CMD.
# "sleep infinity" = no hacer nada y quedarse vivo; los scripts entran con "docker compose exec".
ENTRYPOINT ["/entrypoint.sh"]
CMD ["sleep", "infinity"]
