#!/bin/bash
set -e
# Este es el robot.sh del equipo de navegación tal como está en la Jetson (copiado el 27-nov-2026),
# dentro del repo milo_ws en la carpeta jetson/. Lo único que cambia respecto del de la Jetson son
# las rutas: los paquetes están en ../ros2_ws (el workspace común del repo) y aquí quedan mapas/,
# parches/ y respaldos/; y "build" compila solo hasta milo_mapeo. Corre NATIVO en la Jetson, o
# DENTRO del contenedor del PC, donde lo llama "../robot.sh equipo ..." (carpeta montada en
# /jetson). Ver jetson/README_FUSION.md.
cd "$(dirname "$0")"
RAIZ="$(pwd)"                          # .../milo_ws/jetson  (mapas/, parches/)
WS="$(cd "$RAIZ/.." && pwd)/ros2_ws"   # workspace común del repo (/ros2_ws en el contenedor)

ayuda() {
  cat <<'EOF'
MILO físico: mapeo 2D y navegación autónoma (hoverboard + RPLIDAR C1 + slam_toolbox + Nav2)

  bash instalar.sh           la primera vez: instala todo y compila
  ./robot.sh                 levanta MILO y empieza a mapear
  ./robot.sh teleop          (otra terminal) manejar con el control Xbox (LB + stick izq.) o el teclado
  ./robot.sh mapa [nombre]   (otra terminal) guardar el mapa en mapas/
  ./robot.sh navegar [mapa]  navegación autónoma (AMCL + Nav2) sobre mapas/<mapa>.yaml
                             (sin nombre: el último guardado). Pose inicial: X=.. Y=.. YAW=..
                             o "2D Pose Estimate" en RViz. Metas: "2D Goal Pose" en RViz.
  ./robot.sh vidrios [mapa]  regenerar las zonas prohibidas por vidrio (mapas/<mapa>_keepout.*)
  ./robot.sh ubicar [mapa]   (otra terminal, con navegar) ubicar a MILO en el mapa y pasárselo a AMCL
  ./robot.sh driver          solo el driver de la base (ruedas + seta), para manejar con teleop
  ./robot.sh detener         cerrar TODO (mapeo, navegación, driver, RViz, teleop)
  ./robot.sh panel           panel de botones con todo lo anterior
  ./robot.sh liberar         rearmar la seta de emergencia
  ./robot.sh rviz            abrir RViz aparte
  ./robot.sh puertos         ver los USB conectados
  ./robot.sh build           recompilar

Puertos: /dev/milo_ruedas y /dev/milo_lidar (sudo bash ~/milo_scripts/arreglar_puertos.sh)
Puertos a mano:  LIDAR=/dev/ttyUSB0 HOVER=/dev/ttyUSB1 ./robot.sh
EOF
}

ros() {
  [ -f /opt/ros/humble/setup.bash ] || { echo "[milo] Falta ROS 2 Humble: bash instalar.sh"; exit 1; }
  set +eu
  source /opt/ros/humble/setup.bash
  [ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
  set -e
  # Mismo entorno ROS que ~/.bashrc, también si se lanza desde el escritorio (panel) sin bashrc
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}" ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  [ -f "$HOME/.ros/fastdds_usb.xml" ] && export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$HOME/.ros/fastdds_usb.xml}"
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

# Ruedas y lidar usan dos CP2102 idénticos (mismo serial): by-id no los distingue. Los nombres
# /dev/milo_ruedas y /dev/milo_lidar los crea la regla udev de ~/milo_scripts/arreglar_puertos.sh
# según el puerto físico del hub (no intercambiarlos de puerto).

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
  panel) ros; exec python3 "$RAIZ/panel_robot.py" ;;
  puertos) ls -l /dev/milo_* /dev/serial/by-path/ 2>/dev/null || echo "[milo] No hay puertos USB serie conectados"; exit 0 ;;
  rviz) ros; compilado; exec ros2 launch milo_mapeo rviz.launch.py ;;
  teleop)
    ros
    # Con la navegación corriendo, el teclado entra al twist_mux (gana sobre Nav2).
    SALIDA=/cmd_vel
    if ros2 node list 2>/dev/null | grep -qx /twist_mux; then
      echo "[milo] Navegación activa: el teclado tiene prioridad sobre Nav2 (/cmd_vel_teleop)"
      SALIDA=/cmd_vel_teleop
    fi
    # Tope del teclado: 0.3 m/s lineal (TELEOP_LINEAL); el giro, el máximo de Nav2 (nav2_milo.yaml).
    TL="${TELEOP_LINEAL:-0.3}"
    ros2 run milo_mapeo limitar_teleop --ros-args -p salida:=$SALIDA -p max_lineal:=$TL &
    LIM=$!
    trap 'kill $LIM 2>/dev/null; wait $LIM 2>/dev/null' EXIT
    # Con el control Xbox conectado se maneja con el joystick (./robot.sh teleop teclado fuerza el teclado).
    if [ -e /dev/input/js0 ] && [ "$2" != "teclado" ]; then
      echo "[milo] Control Xbox: mantener LB + stick izquierdo (arriba/abajo avanza, izq/der gira). Soltar LB = parar"
      ros2 run joy joy_node --ros-args -p deadzone:=0.1 -p autorepeat_rate:=20.0 &
      JOY=$!
      trap 'kill $LIM $JOY 2>/dev/null; wait $LIM $JOY 2>/dev/null' EXIT
      # Xbox por Bluetooth (joy 3.x): eje 1 = stick izq. vertical, eje 0 = horizontal, botón 6 = LB (Xbox por Bluetooth). Sin turbo.
      ros2 run teleop_twist_joy teleop_node --ros-args -r cmd_vel:=/cmd_vel_teleop_crudo \
        -p require_enable_button:=true -p enable_button:=${TELEOP_BOTON:-6} -p enable_turbo_button:=-1 \
        -p axis_linear.x:=1 -p scale_linear.x:=$TL -p axis_angular.yaw:=0 -p scale_angular.yaw:=0.4
      exit 0
    fi
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
      -r cmd_vel:=/cmd_vel_teleop_crudo -p speed:=$TL -p turn:=0.4
    exit 0 ;;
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
    # El timeout por defecto (2 s) no alcanza con mapas grandes en la Jetson: "Failed to spin map subscription"
    ros2 run nav2_map_server map_saver_cli -f "$RAIZ/mapas/$n" --ros-args -p save_map_timeout:=20.0
    ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$RAIZ/mapas/$n'}" || true
    echo "[milo] Mapa guardado en mapas/$n.pgm, mapas/$n.yaml (y el grafo en mapas/$n.posegraph / .data)"
    exit 0 ;;
  driver)
    # Solo el driver de la base (ruedas + seta), sin lidar ni navegación. Manejar: ./robot.sh teleop
    ros; compilado
    HOVER="${HOVER:-/dev/milo_ruedas}"
    [ -e "$HOVER" ] || { echo "[milo] No encuentro el hoverboard ($HOVER). Revisa ./robot.sh puertos"; exit 1; }
    CFG="$WS/install/hoverboard_bridge/share/hoverboard_bridge/config"
    echo "[milo] Driver de la base en $HOVER  |  Manejar: ./robot.sh teleop  |  Seta = STOP"
    exec ros2 run hoverboard_bridge bridge --ros-args -r __node:=base_driver_node \
      --params-file "$CFG/hoverboard_bridge.yaml" -p port:="$HOVER" \
      -p calibration_file:="$CFG/hoverboard_calibracion.yaml" \
      ${MILO_SETA_LINEA:+-p estop_gpio_line:=$MILO_SETA_LINEA} ;;   # PC: -1 = sin seta (agregado en milo_ws)
  detener)
    # Cierra TODO lo de MILO (mapeo, navegación, driver, RViz, teleop). Patrones anclados al inicio
    # para no matar shells que solo mencionan estos nombres. No toca el daemon de ros2.
    PAT="^(\S*python3 )?(/opt/ros/humble/(lib|bin/ros2 )|$WS/install/)"
    pkill -INT -f '^\S*python3 /opt/ros/humble/bin/ros2 launch' || true
    for i in $(seq 15); do pgrep -f "$PAT" >/dev/null || break; sleep 1; done
    pkill -TERM -f "$PAT" || true; sleep 2
    pkill -KILL -f "$PAT" || true; sleep 1
    if pgrep -f "$PAT" >/dev/null; then echo "[milo] Quedaron procesos:"; pgrep -af "$PAT"; exit 1; fi
    echo "[milo] Todo detenido"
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
HOVER="${HOVER:-/dev/milo_ruedas}"
LIDAR="${LIDAR:-/dev/milo_lidar}"
[ -e "$HOVER" ] || { echo "[milo] No encuentro el hoverboard ($HOVER). Revisa ./robot.sh puertos o usa HOVER=..."; exit 1; }
{ [ -n "$LIDAR" ] && [ -e "$LIDAR" ]; } || { echo "[milo] No encuentro el RPLIDAR C1 ($LIDAR). Revisa ./robot.sh puertos o usa LIDAR=..."; exit 1; }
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
