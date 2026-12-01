#!/bin/bash
# Prueba automática de Milo: corre una por una las pruebas de docs/prueba_robot_real.md y anota
# OK / FALLA / SALTADA de cada una en un informe. Se usa con ./robot.sh probar [etapas].
#
# En palabras simples: en vez de seguir la guía a mano y anotar en papel, este programa hace cada
# paso que se puede hacer solo (ver qué está enchufado, hablar con el Arduino, levantar ruedas y
# lidar y ver si llegan datos, abrir la cámara y medir cuántas imágenes por segundo llegan...) y
# deja el resultado escrito. Donde hace falta una persona (apretar un botón del control, mirar si
# el brazo se movió) lo pregunta en la terminal. NADA SE MUEVE sin que la persona escriba "si":
# las ruedas nunca reciben velocidad y el brazo solo se mueve en la etapa "brazo", 3 grados y de
# vuelta, una articulación a la vez.
#
# Etapas (en este orden; sin nombrar ninguna corre las de "robot"):
#   sin-robot     pruebas sin nada enchufado: pytest, documentos, el driver del brazo con el
#                 Arduino falso y la parada de la base, y el reto entero con el orquestador de HRI
#                 (~4 min). Sirve en cualquier PC.
#   sensores      ¿están enchufados ruedas, lidar, Arduino del brazo, cámara (y webcam, Xbox)?
#   arduino       el Arduino del brazo contesta (P, E y un comando inválido). No mueve nada.
#   ruedas-lidar  levanta el mapeo del equipo y revisa que lleguen /base/odom, /scan,
#                 /scan_filtered y el mapa (las ruedas no se mueven; el motor del lidar sí gira).
#   camara        abre la cámara de la pinza con la detección y mide cuántas imágenes llegan;
#                 si hay alguien, pide poner una lata de Red Bull delante y comprueba que la vea.
#   xbox          pide apretar A en el control y comprueba que llegue.            (pregunta)
#   brazo         MUEVE EL BRAZO: cada articulación +3° y de vuelta, y la garra.   (pregunta)
#
#   ./robot.sh probar                 = sensores arduino ruedas-lidar camara (nada se mueve)
#   ./robot.sh probar sin-robot       solo las pruebas sin hardware
#   ./robot.sh probar completa        todas, en orden
#   ./robot.sh probar camara brazo    las que se nombren
# SIN_PREGUNTAS=1 salta todo lo que necesita a una persona (queda SALTADA en el informe).
#
# El informe queda en ros2_ws/resultados/pruebas/<fecha>.txt (fuera de git). El programa sale con
# 0 si no hubo ninguna FALLA.
set -u
cd "$(dirname "$0")/.."
RAIZ="$PWD"
C="${CONTENEDOR:-milo}"
AQUI="$RAIZ/pruebas"
mkdir -p ros2_ws/resultados/pruebas
INFORME="ros2_ws/resultados/pruebas/$(date +%Y%m%d_%H%M%S).txt"
FALLAS=0

# ---------- utilidades ----------
anotar() {   # anotar OK|FALLA|SALTADA "<prueba>" "<detalle>"
  printf '%-8s %-44s %s\n' "$1" "$2" "${3:-}" | tee -a "$INFORME"
  [ "$1" = FALLA ] && FALLAS=$((FALLAS + 1))
  return 0
}
titulo() { printf '\n== %s ==\n' "$1" | tee -a "$INFORME"; }
hay_persona() { [ "${SIN_PREGUNTAS:-0}" != 1 ] && [ -r /dev/tty ] && [ -t 1 ]; }
preguntar() {   # preguntar "<texto>" -> 0 si contesta s/si
  local r
  printf '\n  >>> %s (s/n): ' "$1" > /dev/tty
  read -r r < /dev/tty
  case "$r" in s|S|si|SI|sí|Si) return 0 ;; *) return 1 ;; esac
}
esperar_enter() { printf '\n  >>> %s [Enter] ' "$1" > /dev/tty; read -r _ < /dev/tty; }
en_contenedor() { docker exec "$C" bash -ic "$1" 2>/dev/null; }
contar() {   # contar <segundos> [--buscar X] tópico:tipo ...  (corre contar_topicos.py adentro)
  docker exec -i "$C" bash -ic "python3 - --segundos $*" < "$AQUI/contar_topicos.py" 2>/dev/null
}
algo_corriendo() { docker exec "$C" pgrep -f 'ros2 launch' > /dev/null 2>&1; }
hz_de() { awk -v t="$1" '$1 == "HZ" && $2 == t {print $3}' <<< "$2"; }
mayor() { awk -v a="${1:-0}" -v b="$2" 'BEGIN {exit !(a > b)}'; }

docker ps --format '{{.Names}}' | grep -qx "$C" \
  || { echo "[probar] El contenedor $C no está arriba: usa ./robot.sh probar (lo levanta)."; exit 1; }

# Puertos: los que exportó robot.sh (docker/puertos.env) o, si faltan, se buscan aquí.
buscar_puertos() {
  if [ -z "${HOVER:-}" ] || [ ! -e "${HOVER:-/nada}" ] || [ -z "${LIDAR:-}" ] || [ ! -e "${LIDAR:-/nada}" ]; then
    eval "$(python3 docker/detectar_puertos.py 2>/dev/null)"
  fi
  if [ -z "${ARDUINO:-}" ] || [ ! -e "${ARDUINO:-/nada}" ]; then
    ARDUINO="$(python3 -c 'import sys; sys.path.insert(0, "docker"); import detectar_puertos as d; print(d.arduino_brazo())')"
  fi
}

# ---------- etapas ----------
etapa_sin_robot() {
  titulo "Sin robot (no hace falta nada enchufado)"
  local s
  s=$(en_contenedor 'cd /ros2_ws/src/andesrobot_arm && python3 -m pytest -q test 2>&1 | tail -1')
  if grep -q ' passed' <<< "$s" && ! grep -q 'failed\|error' <<< "$s"; then anotar OK "pytest del brazo" "$s"
  else anotar FALLA "pytest del brazo" "$s"; fi
  s=$(en_contenedor 'cd /ros2_ws/src/andesrobot_safety && python3 -m pytest -q test 2>&1 | tail -1')
  if grep -q ' passed' <<< "$s" && ! grep -q 'failed\|error' <<< "$s"; then anotar OK "pytest del filtro de seguridad" "$s"
  else anotar FALLA "pytest del filtro de seguridad" "$s"; fi
  s=$(python3 ros2_ws/src/andesrobot_arm/scripts/revisar_docs.py 2>&1 | tail -1)
  if grep -q '^0 error' <<< "$s"; then anotar OK "documentos (enlaces, figuras, conteos)" "$s"
  else anotar FALLA "documentos (enlaces, figuras, conteos)" "$s"; fi

  # Driver del brazo con el Arduino falso, en el dominio 9: una meta llega; con la parada de la
  # base activa la rechaza; al liberarla la acepta de nuevo.
  s=$(docker exec -e ROS_DOMAIN_ID=9 "$C" bash -c '
    source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash
    setsid ros2 run andesrobot_arm arduino_falso > /tmp/pm_falso.log 2>&1 & A=$!
    sleep 2
    setsid ros2 launch andesrobot_arm brazo_real.launch.py parte:=driver puerto:=/tmp/arduino_falso > /tmp/pm_driver.log 2>&1 & D=$!
    sleep 6
    META="{trajectory: {joint_names: [joint_1,joint_2,joint_3,joint_4,joint_5,joint_6], points: [{positions: [-1.5,-1.57,0,1.57,1.57,0], time_from_start: {sec: 2}}]}}"
    r1=$(timeout 20 ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "$META" 2>&1 | grep -c SUCCEEDED)
    setsid ros2 topic pub /base/emergency_stop std_msgs/msg/Bool "{data: true}" --qos-durability transient_local -r 5 > /dev/null 2>&1 & P=$!
    sleep 3
    r2=$(timeout 20 ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "$META" 2>&1 | grep -c rejected)
    kill -INT -- -$P; sleep 1
    setsid ros2 topic pub /base/emergency_stop std_msgs/msg/Bool "{data: false}" --qos-durability transient_local -r 5 > /dev/null 2>&1 & P=$!
    sleep 3
    r3=$(timeout 20 ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "$META" 2>&1 | grep -c SUCCEEDED)
    kill -INT -- -$P -$D -$A 2>/dev/null; sleep 3; kill -KILL -- -$P -$D -$A 2>/dev/null
    echo "$r1 $r2 $r3"' 2>/dev/null | tail -1)
  read -r r1 r2 r3 <<< "$s"
  [ "${r1:-0}" -ge 1 ] && anotar OK "brazo (Arduino falso): llega a la meta" || anotar FALLA "brazo (Arduino falso): llega a la meta" "ver /tmp/pm_driver.log en el contenedor"
  [ "${r2:-0}" -ge 1 ] && anotar OK "brazo: con la parada de la base, rechaza" || anotar FALLA "brazo: con la parada de la base, rechaza"
  [ "${r3:-0}" -ge 1 ] && anotar OK "brazo: liberada la parada, acepta" || anotar FALLA "brazo: liberada la parada, acepta"

  echo "  (el reto entero con el orquestador de HRI tarda ~2 min)"
  s=$(bash ros2_ws/src/andesrobot_arm/scripts/prueba_orquestador.sh 2>&1)
  if grep -q 'TODO OK' <<< "$s"; then anotar OK "reto entero con el orquestador de HRI" "agarrar, entregar, bolsa y navegación"
  else anotar FALLA "reto entero con el orquestador de HRI" "$(grep -m3 '^FALLO' <<< "$s" | tr '\n' ' ')"; fi
}

etapa_sensores() {
  titulo "Sensores enchufados (./robot.sh sensores)"
  python3 docker/detectar_puertos.py --informe --guardar docker/puertos.env | tee -a "$INFORME"
  HOVER=""; LIDAR=""; ARDUINO=""
  [ -f docker/puertos.env ] && { set -a; . docker/puertos.env; set +a; }
  [ -n "$HOVER" ] && anotar OK "ruedas (hoverboard)" "$HOVER" || anotar FALLA "ruedas (hoverboard)" "¿placa encendida?"
  [ -n "$LIDAR" ] && anotar OK "lidar" "$LIDAR" || anotar FALLA "lidar" "¿directo al PC?"
  [ -n "$ARDUINO" ] && anotar OK "Arduino del brazo" "$ARDUINO" || anotar FALLA "Arduino del brazo" "¿cable USB?"
  local g
  g="$(lsusb -d 2bc5:0614 | sed -E 's#^Bus ([0-9]+) Device ([0-9]+).*#/dev/bus/usb/\1/\2#')"
  if [ -z "$g" ]; then anotar FALLA "cámara de la pinza" "no aparece en USB"
  elif [ ! -w "$g" ]; then anotar FALLA "cámara de la pinza" "sin permiso: regla udev (docker/udev/README.md)"
  else anotar OK "cámara de la pinza" "$g"; fi
}

etapa_arduino() {
  titulo "Arduino del brazo (no mueve nada)"
  buscar_puertos
  if [ -z "${ARDUINO:-}" ]; then anotar FALLA "Arduino contesta" "no encontré el Arduino"; return; fi
  if fuser "$ARDUINO" > /dev/null 2>&1; then
    anotar SALTADA "Arduino contesta" "el puerto lo tiene otro programa (¿brazo-pc o xbox abiertos?)"; return
  fi
  local s codigo v
  s=$(python3 firmware/probar_arduino.py --puerto "$ARDUINO" 2>&1); codigo=$?
  v=$(grep -o 'brazo_mega v[0-9]*' <<< "$s" | head -1)
  if [ "$codigo" = 0 ] && grep -q 'PONG' <<< "$s"; then anotar OK "Arduino contesta" "${v:-PONG}"
  else anotar FALLA "Arduino contesta" "$(tail -2 <<< "$s" | tr '\n' ' ')"; fi
  case "$v" in *v5) ;; "") ;; *) anotar FALLA "versión del firmware" "$v (hace falta v5: firmware/cargar_firmware.sh)" ;; esac
}

etapa_ruedas_lidar() {
  titulo "Ruedas y lidar (las ruedas NO se mueven)"
  buscar_puertos
  if [ -z "${HOVER:-}" ] || [ -z "${LIDAR:-}" ]; then
    anotar FALLA "ruedas y lidar dan datos" "no encontré:${HOVER:+}${HOVER:- ruedas}${LIDAR:+}${LIDAR:- lidar}"; return
  fi
  if algo_corriendo; then anotar SALTADA "ruedas y lidar dan datos" "ya hay algo corriendo en el contenedor: ciérralo"; return; fi
  docker exec -d -e HOVER="$HOVER" -e LIDAR="$LIDAR" -e RVIZ=false -e MILO_SETA_LINEA=-1 -e MILO_CAMARA=false \
    "$C" bash -ic '/jetson/robot.sh > /tmp/pm_equipo.log 2>&1'
  echo "  (esperando 20 s a que arranquen ruedas, lidar y el mapa)"
  sleep 20
  local s; s=$(en_contenedor 'python3 /jetson/revisar.py --espera 6')
  grep -E '^\s+(OK|FALLA)' <<< "$s" | while read -r estado nombre detalle; do
    [ "$estado" = OK ] && anotar OK "$nombre" "$detalle" || anotar FALLA "$nombre" "$detalle"
  done
  FALLAS=$((FALLAS + $(grep -cE '^\s+FALLA' <<< "$s")))
  en_contenedor '/jetson/robot.sh detener' > /dev/null
}

etapa_camara() {
  titulo "Cámara de la pinza"
  local g; g="$(lsusb -d 2bc5:0614 | sed -E 's#^Bus ([0-9]+) Device ([0-9]+).*#/dev/bus/usb/\1/\2#')"
  if [ -z "$g" ] || [ ! -w "$g" ]; then anotar FALLA "cámara da imágenes" "no está o sin permiso"; return; fi
  if algo_corriendo; then anotar SALTADA "cámara da imágenes" "ya hay algo corriendo en el contenedor: ciérralo"; return; fi
  docker exec -d "$C" bash -ic 'ros2 launch andesrobot_arm camara_real.launch.py alineada:=true deteccion:=true modelo:=objetos > /tmp/pm_camara.log 2>&1'
  echo "  (esperando 15 s a que arranque la cámara y cargue el modelo)"
  sleep 15
  local s; s=$(contar 5 /gripper_camera/color/image_raw:sensor_msgs/msg/Image \
    /gripper_camera/depth/image_raw:sensor_msgs/msg/Image /arm/deteccion/objetos:std_msgs/msg/String)
  local hc hd hy
  hc=$(hz_de /gripper_camera/color/image_raw "$s"); hd=$(hz_de /gripper_camera/depth/image_raw "$s")
  hy=$(hz_de /arm/deteccion/objetos "$s")
  mayor "$hc" 20 && anotar OK "imagen de color" "${hc} Hz" || anotar FALLA "imagen de color" "${hc:-0} Hz (se esperan ~30)"
  mayor "$hd" 20 && anotar OK "imagen de profundidad" "${hd} Hz" || anotar FALLA "imagen de profundidad" "${hd:-0} Hz (se esperan ~30)"
  mayor "$hy" 3 && anotar OK "detección de objetos" "${hy} Hz" || anotar FALLA "detección de objetos" "${hy:-0} Hz (se esperan ~10)"
  if hay_persona; then
    esperar_enter "Pon una lata de Red Bull a 30-60 cm delante de la cámara y aprieta Enter"
    s=$(contar 8 --buscar redbull /arm/deteccion/objetos:std_msgs/msg/String)
    grep -q 'ENCONTRADO /arm/deteccion/objetos si' <<< "$s" \
      && anotar OK "ve el Red Bull" || anotar FALLA "ve el Red Bull" "no apareció 'redbull' en 8 s"
  else
    anotar SALTADA "ve el Red Bull" "sin persona"
  fi
  docker exec "$C" pkill -INT -f camara_real.launch.py > /dev/null 2>&1
  sleep 4
}

etapa_xbox() {
  titulo "Control de Xbox"
  local js; js=$(ls /dev/input/js* 2>/dev/null | head -1)
  if [ -z "$js" ]; then anotar FALLA "control conectado" "no hay /dev/input/js*"; return; fi
  anotar OK "control conectado" "$js"
  if ! hay_persona; then anotar SALTADA "botones del control" "sin persona"; return; fi
  printf '\n  >>> Aprieta el botón A del control (10 s)...\n' > /dev/tty
  # Cada evento del joystick son 8 bytes: tiempo (4), valor (2), tipo (1), número (1). Tipo 1 =
  # botón; 0x80 marca los eventos iniciales (no son de la persona). A es el botón 0 en el Xbox.
  local b
  b=$(timeout 10 python3 -c '
import struct, sys
with open(sys.argv[1], "rb") as f:
    while True:
        t, valor, tipo, num = struct.unpack("IhBB", f.read(8))
        if tipo == 1 and valor == 1:
            print(num); break' "$js" 2>/dev/null)
  if [ -z "$b" ]; then anotar FALLA "botones del control" "no llegó ningún botón en 10 s"
  elif [ "$b" = 0 ]; then anotar OK "botones del control" "llegó A (botón 0)"
  else anotar OK "botones del control" "llegó el botón $b (A suele ser el 0: revisar el mapeo)"; fi
}

etapa_brazo() {
  titulo "Brazo (SE MUEVE)"
  if ! hay_persona; then anotar SALTADA "brazo se mueve" "necesita a una persona"; return; fi
  buscar_puertos
  if [ -z "${ARDUINO:-}" ]; then anotar FALLA "brazo se mueve" "no encontré el Arduino"; return; fi
  if fuser "$ARDUINO" > /dev/null 2>&1; then anotar SALTADA "brazo se mueve" "el puerto lo tiene otro programa"; return; fi
  cat > /dev/tty <<'EOF'

  Antes de seguir:
    - 24 V encendidos y UNA PERSONA CON LA MANO EN EL CORTE de energía.
    - Nadie a menos de 1 m del brazo; nada alrededor.
    - Cada articulación se va a mover 3 grados y volver, una por vez, despacio.
EOF
  if ! preguntar "¿Está todo listo y alguien en el corte de energía? Escribe s para mover"; then
    anotar SALTADA "brazo se mueve" "la persona no confirmó"; return
  fi
  local j
  for j in 1 2 3 4 5 6; do
    if python3 firmware/probar_arduino.py --puerto "$ARDUINO" --articulacion "$j" --grados 3 --volver --vel 150 > /tmp/pm_j$j.log 2>&1; then
      if preguntar "¿J$j se movió un poco y volvió?"; then anotar OK "J$j se mueve y vuelve"
      else anotar FALLA "J$j se mueve y vuelve" "la persona dice que no (¿driver, cable, micropasos?)"; fi
    else
      anotar FALLA "J$j se mueve y vuelve" "$(tail -1 /tmp/pm_j$j.log)"
    fi
  done
  if python3 firmware/probar_arduino.py --puerto "$ARDUINO" --servo 297 240 297 --pausa 1.5 > /tmp/pm_garra.log 2>&1 \
     && preguntar "¿La garra se cerró un poco y volvió a abrir?"; then anotar OK "garra abre y cierra"
  else anotar FALLA "garra abre y cierra" "ver /tmp/pm_garra.log"; fi
  echo "  Recuerda: el cero no cambió; si el brazo no estaba en la pose de arranque, calíbralo (paso 7)."
}

# ---------- qué correr ----------
etapas=("$@")
[ ${#etapas[@]} = 0 ] && etapas=(sensores arduino ruedas-lidar camara)
[ "${etapas[0]}" = completa ] && etapas=(sin-robot sensores arduino ruedas-lidar camara xbox brazo)
{
  echo "Prueba automática de Milo · $(date '+%Y-%m-%d %H:%M') · $(git -C "$RAIZ" rev-parse --short HEAD 2>/dev/null)"
  echo "Etapas: ${etapas[*]}"
} | tee "$INFORME"
for e in "${etapas[@]}"; do
  case "$e" in
    sin-robot) etapa_sin_robot ;;
    sensores) etapa_sensores ;;
    arduino) etapa_arduino ;;
    ruedas-lidar) etapa_ruedas_lidar ;;
    camara) etapa_camara ;;
    xbox) etapa_xbox ;;
    brazo) etapa_brazo ;;
    *) echo "[probar] Etapa desconocida: $e (sin-robot sensores arduino ruedas-lidar camara xbox brazo completa)"; exit 2 ;;
  esac
done
echo | tee -a "$INFORME"
if [ "$FALLAS" = 0 ]; then echo "RESULTADO: sin fallas" | tee -a "$INFORME"
else echo "RESULTADO: $FALLAS falla(s)" | tee -a "$INFORME"; fi
echo "Informe: $INFORME"
[ "$FALLAS" = 0 ]
