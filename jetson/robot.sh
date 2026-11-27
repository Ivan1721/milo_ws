#!/bin/bash
set -e
# FUSIÓN 27-nov-2026: este es el robot.sh del equipo de navegación (corre NATIVO en la Jetson,
# sin Docker), ahora dentro del repo milo_ws en la carpeta jetson/. Lo único que cambió respecto
# del zip milo_completo_20261127 son las rutas: los paquetes están en ../ros2_ws (el workspace
# común del repo) y aquí quedan mapas/, parches/ y respaldos/. En el PC de desarrollo NO se usa
# este script: ahí va el ../robot.sh (Docker). Ver jetson/README_FUSION.md.
cd "$(dirname "$0")"
RAIZ="$(pwd)"                    # .../milo_ws/jetson  (mapas/, parches/)
WS="$(cd "$RAIZ/.." && pwd)/ros2_ws"   # workspace común del repo

ayuda() {
  cat <<'EOF'
MILO físico: mapeo 2D y navegación autónoma (hoverboard + RPLIDAR C1 + slam_toolbox + Nav2)

  bash instalar.sh           la primera vez: instala todo y compila
  ./robot.sh                 levanta MILO y empieza a mapear
  ./robot.sh teleop          (otra terminal) manejar con el teclado
  ./robot.sh mapa [nombre]   (otra terminal) guardar el mapa en mapas/
  ./robot.sh navegar [mapa]  navegación autónoma (AMCL + Nav2) sobre mapas/<mapa>.yaml
                             (sin nombre: el último guardado). Pose inicial: X=.. Y=.. YAW=..
                             o "2D Pose Estimate" en RViz. Metas: "2D Goal Pose" en RViz.
  ./robot.sh vidrios [mapa]  regenerar las zonas prohibidas por vidrio (mapas/<mapa>_keepout.*)
  ./robot.sh ubicar [mapa]   (otra terminal, con navegar) ubicar a MILO en el mapa y pasárselo a AMCL
  ./robot.sh liberar         rearmar la seta de emergencia
  ./robot.sh rviz            abrir RViz aparte
  ./robot.sh puertos         ver los USB conectados
  ./robot.sh build           recompilar

Puertos a mano:  LIDAR=/dev/ttyUSB0 HOVER=/dev/ttyUSB1 ./robot.sh
EOF
}

ros() {
  [ -f /opt/ros/humble/setup.bash ] || { echo "[milo] Falta ROS 2 Humble: bash instalar.sh"; exit 1; }
  set +eu
  source /opt/ros/humble/setup.bash
  [ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
  set -e
  # tf2_ros PARCHADO para TODOS los nodos (RViz, AMCL, costmaps, SLAM...): el de Humble se
  # bloquea (deadlock en waitForTransform). Ver parches/README.md. Solo la biblioteca, sin setup.bash.
  if [ -f "$RAIZ/parches/install/tf2_ros/lib/libtf2_ros.so" ]; then
    export LD_LIBRARY_PATH="$RAIZ/parches/install/tf2_ros/lib:${LD_LIBRARY_PATH:-}"
  else
    echo "[milo] AVISO: falta el tf2_ros parchado (./robot.sh build): RViz/AMCL se pueden congelar"
  fi
}

compilado() {
  [ -d "$WS/install/milo_mapeo" ] && [ -d "$WS/install/hoverboard_bridge" ] && [ -d "$WS/install/rplidar_ros" ] \
    || { echo "[milo] Falta compilar: ./robot.sh build"; exit 1; }
}

buscar_lidar() {
  ls /dev/serial/by-id/ 2>/dev/null | grep -iE 'silicon_labs|cp210' | head -1 | sed 's|^|/dev/serial/by-id/|'
}

case "${1:-}" in
  -h|--help|ayuda) ayuda; exit 0 ;;
  build)
    ros
    # tf2_ros parchado solo para RViz (deadlock de Humble que congela RViz; ver parches/README.md)
    if [ ! -f "$RAIZ/parches/install/tf2_ros/lib/libtf2_ros.so" ]; then
      (cd "$RAIZ/parches" && colcon build --packages-select tf2_ros \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF)
    fi
    # --packages-up-to milo_mapeo: compila SOLO milo_mapeo y lo que necesita (hoverboard_bridge,
    # rplidar_ros, andesrobot_description). El resto del workspace (brazo, MoveIt, Gazebo) pide
    # paquetes que la Jetson no tiene instalados y no hace falta para mapear ni navegar.
    cd "$WS"; colcon build --symlink-install --packages-up-to milo_mapeo; exit 0 ;;
  puertos) ls -l /dev/serial/by-id/ 2>/dev/null || echo "[milo] No hay puertos USB serie conectados"; exit 0 ;;
  rviz) ros; compilado; exec ros2 launch milo_mapeo rviz.launch.py ;;
  teleop)
    ros
    # Con la navegación corriendo, el teclado entra al twist_mux (gana sobre Nav2).
    if ros2 node list 2>/dev/null | grep -qx /twist_mux; then
      echo "[milo] Navegación activa: el teclado tiene prioridad sobre Nav2 (/cmd_vel_teleop)"
      exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop
    fi
    exec ros2 run teleop_twist_keyboard teleop_twist_keyboard ;;
  vidrios)
    ros
    n="${2:-$(ls -t "$RAIZ"/mapas/*.yaml 2>/dev/null | grep -v _keepout | head -1 | xargs -r basename | sed 's/\.yaml$//')}"
    [ -f "$RAIZ/mapas/$n.yaml" ] || { echo "[milo] No existe mapas/$n.yaml"; exit 1; }
    ros2 run milo_mapeo zonas_vidrio "$RAIZ/mapas/$n.yaml"
    exit 0 ;;
  ubicar)
    ros
    a2="${2:-}"; [ "${a2#-}" != "$a2" ] && a2=""
    n="${a2:-$(ls -t "$RAIZ"/mapas/*.yaml 2>/dev/null | grep -v _keepout | head -1 | xargs -r basename | sed 's/\.yaml$//')}"
    [ -f "$RAIZ/mapas/$n.yaml" ] || { echo "[milo] No existe mapas/$n.yaml"; exit 1; }
    shift; [ $# -gt 0 ] && [ "$1" = "$n" ] && shift
    exec ros2 run milo_mapeo ubicar "$RAIZ/mapas/$n.yaml" "$@" ;;
  navegar) ;;
  mapa)
    ros
    n="${2:-milo_$(date +%Y%m%d_%H%M)}"
    mkdir -p "$RAIZ/mapas"
    ros2 run nav2_map_server map_saver_cli -f "$RAIZ/mapas/$n"
    ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$RAIZ/mapas/$n'}" || true
    echo "[milo] Mapa guardado en mapas/$n.pgm, mapas/$n.yaml (y el grafo en mapas/$n.posegraph / .data)"
    exit 0 ;;
  liberar)
    ros
    ros2 topic pub --once /base/emergency_stop/pantalla std_msgs/msg/Bool "{data: false}" --qos-durability transient_local
    ros2 service call /base/emergency_stop/rearmar std_srvs/srv/Trigger
    exit 0 ;;
  "") ;;
  *) ayuda; exit 1 ;;
esac

MODO="${1:-mapeo}"
ros
compilado
HOVER="${HOVER:-/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0}"
LIDAR="${LIDAR:-$(buscar_lidar)}"
[ -e "$HOVER" ] || { echo "[milo] No encuentro el hoverboard ($HOVER). Revisa ./robot.sh puertos o usa HOVER=..."; exit 1; }
{ [ -n "$LIDAR" ] && [ -e "$LIDAR" ]; } || { echo "[milo] No encuentro el RPLIDAR C1. Revisa ./robot.sh puertos o usa LIDAR=..."; exit 1; }
if [ -n "${DISPLAY:-}" ]; then RVIZ="${RVIZ:-true}"; else RVIZ="${RVIZ:-false}"; fi

if [ "$MODO" = navegar ]; then
  n="${2:-$(ls -t "$RAIZ"/mapas/*.yaml 2>/dev/null | grep -v _keepout | head -1 | xargs -r basename | sed 's/\.yaml$//')}"
  MAPA="$RAIZ/mapas/$n.yaml"; VIDRIO="$RAIZ/mapas/${n}_keepout.yaml"
  [ -f "$MAPA" ] || { echo "[milo] No existe mapas/$n.yaml"; exit 1; }
  [ -f "$VIDRIO" ] || ros2 run milo_mapeo zonas_vidrio "$MAPA"
  echo
  echo "[milo] Mapa:       $MAPA"
  echo "[milo] Vidrios:    $VIDRIO"
  echo "[milo] Pose ini.:  x=${X:-0} y=${Y:-0} yaw=${YAW:-0}  (si no calza: ./robot.sh ubicar, o 2D Pose Estimate)"
  echo "[milo] Metas: 2D Goal Pose en RViz | Tomar el control: ./robot.sh teleop | Seta = STOP"
  echo
  exec ros2 launch milo_mapeo navegacion.launch.py hoverboard_port:="$HOVER" lidar_port:="$LIDAR" \
    rviz:="$RVIZ" mapa:="$MAPA" mapa_vidrio:="$VIDRIO" x:="${X:-0.0}" y:="${Y:-0.0}" yaw:="${YAW:-0.0}"
fi

echo
echo "[milo] Hoverboard: $HOVER"
echo "[milo] Lidar:      $LIDAR"
echo "[milo] Otra terminal: ./robot.sh teleop    |    Guardar: ./robot.sh mapa <nombre>"
echo
exec ros2 launch milo_mapeo mapeo.launch.py hoverboard_port:="$HOVER" lidar_port:="$LIDAR" rviz:="$RVIZ"
