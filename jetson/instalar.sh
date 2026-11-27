#!/bin/bash
set -e
cd "$(dirname "$0")"
chmod +x robot.sh
REINICIAR=0
paso() { echo; echo "[milo] $*"; }

. /etc/os-release
[ "$VERSION_CODENAME" = "jammy" ] || { echo "[milo] Esto necesita Ubuntu 22.04 (JetPack 6). Este equipo tiene $PRETTY_NAME."; exit 1; }

paso "1/4 ROS 2 Humble"
if [ ! -f /opt/ros/humble/setup.bash ]; then
  sudo apt update
  sudo apt install -y software-properties-common curl
  sudo add-apt-repository -y universe
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
  sudo apt update
  sudo apt install -y ros-humble-ros-base
else
  echo "[milo] Ya está instalado."
fi

paso "2/4 Paquetes del mapeo, la navegación y la cámara"
sudo apt update
sudo apt install -y \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-rviz2 \
  ros-humble-slam-toolbox \
  ros-humble-nav2-map-server \
  ros-humble-laser-filters \
  ros-humble-teleop-twist-keyboard \
  ros-humble-navigation2 \
  ros-humble-twist-mux \
  ros-humble-cv-bridge python3-opencv \
  python3-colcon-common-extensions build-essential cmake \
  python3-serial python3-numpy python3-yaml \
  gpiod
for g in dialout gpio; do
  if getent group $g >/dev/null && ! id -nG "$USER" | grep -qw $g; then
    sudo usermod -aG $g "$USER"
    REINICIAR=1
  fi
done

paso "3/4 Seta de emergencia (overlay del pin 7)"
PULL=/proc/device-tree/bus@0/pinmux@2430000/milo-estop-pinmux/hdr40-pin7/nvidia,pull
if [ -f "$PULL" ] && [ "$(od -An -tx1 "$PULL" | tr -d ' \n')" = "00000001" ]; then
  echo "[milo] Ya está instalado."
else
  read -r -p "[milo] El overlay de la seta no está. ¿Instalarlo? Modifica el arranque de la Jetson (deja respaldo) [S/n] " r
  if [ -z "$r" ] || [[ "$r" =~ ^[sSyY] ]]; then
    sudo bash ../ros2_ws/src/externos/milo_base_driver/seta_emergencia/overlay/instalar.sh
    REINICIAR=1
  else
    echo "[milo] Se instala después con: sudo bash ../ros2_ws/src/externos/milo_base_driver/seta_emergencia/overlay/instalar.sh"
  fi
fi

paso "4/4 Compilar"
./robot.sh build

echo
if [ "$REINICIAR" = 1 ]; then
  echo "[milo] Listo. Reinicia la Jetson una vez:  sudo reboot"
  echo "[milo] Después:  cd $(pwd) && ./robot.sh"
else
  echo "[milo] Listo. Para mapear:  ./robot.sh"
fi
