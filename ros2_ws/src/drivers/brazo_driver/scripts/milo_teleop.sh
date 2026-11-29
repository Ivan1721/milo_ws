#!/usr/bin/env bash
# Teleop de MILO con el control de Xbox: BRAZO + GARRA + RUEDAS, todo desde aquí.
#   - Joystick derecho ↑↓ + RT: brazo (A cambia J1 -> ... -> J6 -> Garra)
#   - Joystick izquierdo + LB: ruedas (↑↓ avanzar, ←→ girar)
#   - Y: la pose actual es el nuevo home · B: parar todo
#
# Es el milo_teleop.sh que el equipo usa en la Jetson (ícono "MILO teleop" del escritorio,
# 26-nov-2026), adaptado para correr con el workspace del repo YA cargado: dentro del contenedor
# (lo llama ./robot.sh xbox) o nativo en la Jetson después de "source install/setup.bash".
# Cambios respecto del original: no carga ~/ros2_ws ni llama a ~/milo_ws/robot.sh (abre el driver
# de la base con el mismo comando que "robot.sh driver"), y la seta se puede desactivar.
#
# Qué levanta:
#   1. El driver de la base (hoverboard_bridge: ruedas + seta), SOLO si no está corriendo ya y si
#      el puerto $HOVER existe. Sin hoverboard sigue con el brazo solo.
#   2. limitar_teleop (milo_mapeo): /cmd_vel_teleop_crudo -> /cmd_vel, o -> /cmd_vel_teleop si la
#      navegación (twist_mux) está corriendo, así el control le gana a Nav2.
#   3. El driver del brazo (ventana + control), que publica también el Twist de las ruedas.
# Al cerrar la ventana se cierra lo que se abrió aquí. Registro: ~/.ros/milo_teleop.log
#
# Uso:   milo_teleop.sh [solo_brazo] [arg:=valor del launch...]
# Variables:
#   HOVER=/dev/...   puerto del hoverboard (por defecto el CH340 "USB Serial" de la Jetson)
#   SETA=-1          sin seta de emergencia (un PC no tiene el pin 7 de la Jetson; por defecto 144)
LOG="$HOME/.ros/milo_teleop.log"
mkdir -p "$HOME/.ros"
set +u
export DISPLAY="${DISPLAY:-:0}"
SETA="${SETA:-144}"

aviso() {  # en la terminal y, si se lanzó con doble clic (sin terminal), en una ventana
  echo "[milo_teleop] $1"
  [ ! -t 1 ] && command -v zenity >/dev/null && { zenity --warning --title="MILO teleop" --width=500 --text="$1" </dev/null >/dev/null 2>&1 & }
}

ros2 pkg prefix brazo_driver >/dev/null 2>&1 || { aviso "No encuentro brazo_driver: falta compilar o cargar el workspace (source install/setup.bash)."; exit 1; }
python3 -c 'import serial' 2>/dev/null || { aviso "Falta pyserial (python3-serial). En el PC: ./robot.sh imagen para reconstruir la imagen de Docker."; exit 1; }
[ -e /dev/input/js0 ] || aviso "No veo el control de Xbox (/dev/input/js0). Conéctalo (USB o Bluetooth): la ventana se abre igual y lo toma cuando aparezca."

# Uno solo a la vez (pelearían por el puerto del Arduino del brazo). Con un candado (flock):
# se suelta solo cuando se cierra, aunque se caiga.
exec 9>"$HOME/.ros/brazo_driver.lock"
if ! flock -n 9; then
  aviso "El teleop de MILO (o el driver del brazo) ya está abierto."
  exit 0
fi

{
# Cada hijo va en su propio grupo de procesos (setsid): al cerrar se le manda TERM al grupo
# entero (ros2 run + el nodo). SIGINT no sirve: en un script, lo de segundo plano lo ignora.
HIJOS=()
cerrar() {
  for pid in "${HIJOS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null; done
  for i in $(seq 25); do
    vivos=0; for pid in "${HIJOS[@]}"; do kill -0 -- "-$pid" 2>/dev/null && vivos=1; done
    [ $vivos = 0 ] && return; sleep 0.2
  done
  for pid in "${HIJOS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
}
trap cerrar EXIT
trap 'exit 130' INT TERM

EXTRA=(seta_linea:="$SETA")
[ "$SETA" -lt 0 ] && echo "[milo_teleop] SIN seta de emergencia (SETA=$SETA): para parar, botón B o cortar la energía"
if [ "${1:-}" = "solo_brazo" ]; then
  shift
  EXTRA+=(ruedas:=false)
  echo "[milo_teleop] Solo brazo (sin ruedas)"
elif ! ros2 pkg prefix milo_mapeo >/dev/null 2>&1 || ! ros2 pkg prefix hoverboard_bridge >/dev/null 2>&1; then
  aviso "No encuentro milo_mapeo / hoverboard_bridge (falta compilar). Abro solo el brazo."
  EXTRA+=(ruedas:=false)
else
  # 1. Driver de la base, si no está corriendo.
  if pgrep -f "hoverboard_bridge/lib/hoverboard_bridge/bridge" >/dev/null; then
    echo "[milo_teleop] El driver de la base ya está corriendo: lo uso"
  else
    HOVER="${HOVER:-/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0}"
    if [ -e "$HOVER" ]; then
      echo "[milo_teleop] Abro el driver de la base ($HOVER)"
      # Mismo comando que "robot.sh driver" del equipo: sus parámetros y su calibración.
      CFG="$(ros2 pkg prefix hoverboard_bridge)/share/hoverboard_bridge/config"
      setsid ros2 run hoverboard_bridge bridge --ros-args -r __node:=base_driver_node \
        --params-file "$CFG/hoverboard_bridge.yaml" -p port:="$HOVER" \
        -p calibration_file:="$CFG/hoverboard_calibracion.yaml" -p estop_gpio_line:="$SETA" &
      HIJOS+=($!)
    else
      aviso "No encuentro el hoverboard ($HOVER): las ruedas no se van a mover. El brazo sí. (Otro puerto: HOVER=/dev/ttyUSB1)"
    fi
  fi
  # 2. Limitador -> /cmd_vel, o /cmd_vel_teleop si está la navegación (twist_mux).
  SALIDA=/cmd_vel
  if pgrep -f "twist_mux" >/dev/null; then
    SALIDA=/cmd_vel_teleop
    echo "[milo_teleop] Navegación activa: el control le gana a Nav2 (/cmd_vel_teleop)"
  fi
  setsid ros2 run milo_mapeo limitar_teleop --ros-args -p salida:=$SALIDA -p max_lineal:=0.3 &
  HIJOS+=($!)
fi

# 3. Brazo + ventana (publica también las ruedas). Al cerrar la ventana, se cierra todo.
ros2 launch brazo_driver brazo.launch.py "${EXTRA[@]}" "$@"
} 2>&1 | tee "$LOG"
estado=${PIPESTATUS[0]}
exit "$estado"
