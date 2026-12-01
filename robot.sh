#!/bin/bash
# Milo FÍSICO — en el computador de Milo (hoverboard + RPLIDAR C1 por USB).
#
#   ./robot.sh               levanta Milo: ruedas, lidar, filtro de seguridad y slam_toolbox
#   ./robot.sh teleop        (otra terminal) manejar a Milo con el teclado
#   ./robot.sh mapa [nombre] (otra terminal) guardar el mapa  (default: milo_AAAAMMDD_HHMM)
#   ./robot.sh rviz          abrir RViz aparte (en el portátil de Milo o en otro PC de la red)
#   ./robot.sh sensores      EMPEZAR AQUÍ: dice qué hay enchufado (ruedas, lidar, Arduino, cámara, Xbox) y guarda los puertos
#   ./robot.sh puertos       lista los puertos USB conectados (para docker/udev)
#   ./robot.sh shell         terminal dentro del contenedor
#   ./robot.sh build         recompilar el workspace
#   ./robot.sh stop          apagar el contenedor
#   ./robot.sh nav <mapa>    navegación autónoma (AMCL + Nav2) con un mapa ya guardado (SIN PROBAR)
#   ./robot.sh ir <lugar>    (otra terminal) mandar a Milo a una ubicación (ver ./robot.sh ir --lista)
#   ./robot.sh camara [alineada:=true] [deteccion:=true]   solo la cámara de la pinza (+ detección YOLOE en vivo)
#   ./robot.sh brazo [rviz:=false] [moveit:=false sliders:=true]   brazo real: Arduino Mega + MoveIt o sliders
#   ./robot.sh brazo-pc      TODO el brazo: driver en la Orin por IP + MoveIt, sliders, grabar/reproducir y cámara
#   ./robot.sh xbox [solo_brazo]   control de Xbox: brazo + garra + ruedas (el teleop del equipo), todo en este PC
#   ./robot.sh equipo [...]  mapeo y navegación DEL EQUIPO (lo de la Jetson): equipo | equipo mapa <n> | equipo navegar <mapa> | equipo ayuda
#   ./robot.sh todo [navegar [mapa]]   TODO MILO en este PC: ruedas + lidar + mapeo (o navegación) del equipo + brazo + cámara
#   ./robot.sh probar [etapas]   prueba automática con informe: sensores, Arduino, ruedas y lidar, cámara (sin-robot, xbox, brazo, completa)
#   ./robot.sh revisar       (otra terminal) dice si de verdad llegan ruedas, lidar y mapa del mapeo/navegación del equipo
#   ./robot.sh imagen        reconstruir la imagen de Docker (después de cambiar algo en docker/)
#
# Puertos (por defecto /dev/rplidar y /dev/hoverboard, ver docker/udev/README.md). Sin udev:
#   LIDAR=/dev/ttyUSB0 HOVER=/dev/ttyUSB1 ./robot.sh
set -e
# (Las líneas 2-26 de arriba son la ayuda que imprime "sed -n '2,26p'" si escribes una opción
#  que no existe. Los comentarios explicativos van desde aquí.)
#
# "set -e": si un comando falla, el script se detiene.
# Ir a la carpeta de este script (milo_ws) y cargar las funciones comunes.
cd "$(dirname "$0")"
source docker/lib.sh

# Puertos serie. ${LIDAR:-/dev/rplidar} = usa la variable LIDAR si la escribiste antes del comando
# (LIDAR=/dev/ttyUSB0 ./robot.sh); si no, /dev/rplidar (nombre fijo que crean las reglas udev).
# Antes de los valores por defecto: los puertos que guardó "./robot.sh sensores" en
# docker/puertos.env (HOVER=..., LIDAR=..., ARDUINO=..., por puerto físico del PC). Solo se usa
# cada uno si no lo escribiste tú antes del comando y si ese puerto sigue existiendo (si moviste
# un cable ya no existe, y más abajo se vuelve a buscar solo).
if [ -f docker/puertos.env ]; then
  while IFS='=' read -r clave valor; do
    case "$clave" in
      HOVER|LIDAR|ARDUINO) [ -z "${!clave:-}" ] && [ -e "$valor" ] && export "$clave=$valor" ;;
    esac
  done < docker/puertos.env
fi
LIDAR="${LIDAR:-/dev/rplidar}"
HOVER="${HOVER:-/dev/hoverboard}"
# Arduino Mega del brazo (firmware/brazo_mega): /dev/arduino_brazo con la regla udev.
ARDUINO="${ARDUINO:-/dev/arduino_brazo}"
# Dominio de ROS 2 del robot real: 7, el mismo que usa la Jetson (Orin) en su ~/.bashrc. Así el
# contenedor de este PC y la Orin se ven por el cable. (Antes era 0 si no se escribía; y como
# docker compose recrea el contenedor cuando cambia, mezclar comandos con y sin la variable
# cerraba lo que estuviera corriendo.) Se puede cambiar: ROS_DOMAIN_ID=3 ./robot.sh ...
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
# La Orin por el cable de red (PC 10.43.0.1, Orin 10.43.0.146; ver firmware/README.md, paso 10).
ORIN="${ORIN:-10.43.0.146}"
# Puerto del Arduino del brazo EN LA ORIN: por id, no cambia con el orden de conexión.
ORIN_PUERTO="${ORIN_PUERTO:-/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0}"
# RViz junto con Milo: sí si hay pantalla (portátil de Milo), no si se corre sin pantalla (SSH).
# Se puede forzar: RVIZ=false ./robot.sh
if [ -n "$DISPLAY" ]; then RVIZ="${RVIZ:-true}"; else RVIZ="${RVIZ:-false}"; fi

# Primer "case": opciones que NO necesitan el contenedor en modo robot.
case "$1" in
  sensores)
    # Qué hay enchufado y dónde: ruedas, lidar, Arduino del brazo, cámara de la pinza, webcam y
    # control de Xbox, en una tabla (OK / -- con la causa más probable). Los tres puertos serie
    # quedan guardados en docker/puertos.env y los demás comandos los usan solos: no hace falta
    # reglas udev ni escribir HOVER=... LIDAR=... cada vez. Tarda unos 5 s (escucha cada puerto);
    # no abre el Arduino (lo reiniciaría). Correrlo de nuevo si se cambian los cables de lugar.
    exec python3 docker/detectar_puertos.py --informe --guardar docker/puertos.env ;;
  puertos)
    # Recorre todos los puertos serie USB conectados (ttyUSB = adaptadores tipo CP2102/CH340,
    # ttyACM = placas tipo Arduino) y muestra sus datos de fábrica para las reglas udev.
    for d in /dev/ttyUSB* /dev/ttyACM*; do
      # Si no hay ninguno, el patrón queda literal ("/dev/ttyUSB*"): "-e" lo descarta.
      [ -e "$d" ] || continue
      echo "== $d"
      # udevadm muestra los atributos del dispositivo; grep -m3 se queda con los 3 primeros
      # idVendor / idProduct / serial (los que se copian en docker/udev/99-milo.rules).
      udevadm info -a -n "$d" | grep -m3 -E 'ATTRS\{(idVendor|idProduct|serial)\}'
    done
    # Si las reglas udev ya están instaladas, se ven los enlaces fijos.
    ls -l /dev/rplidar /dev/hoverboard /dev/arduino_brazo 2>/dev/null || true
    exit 0 ;;
  rviz)
    # Si el contenedor ya está corriendo (Milo andando en este mismo portátil): abrir RViz
    # DENTRO de ese contenedor, sin reiniciarlo.
    milo_init robot
    if milo_running; then
      milo_display
      exec $DC exec ros bash -ic 'ros2 launch andesrobot_bringup rviz_mapping.launch.py'
    fi
    # Si no (otro PC de la red): contenedor normal (sin USB), solo RViz.
    # Se conecta por la red a los topics que publica Milo (misma red y mismo ROS_DOMAIN_ID).
    milo_init sim
    milo_up
    exec $DC exec ros bash -ic 'ros2 launch andesrobot_bringup rviz_mapping.launch.py' ;;
esac

# Desde aquí: modo robot (docker compose suma compose.robot.yaml = acceso a los USB).
milo_init robot
case "$1" in
  # Mismas opciones que en sim.sh (ver comentarios allá).
  teleop) milo_need_running; exec $DC exec ros bash -ic "$TELEOP_CMD" ;;
  mapa)   milo_save_map "${2:-milo_$(date +%Y%m%d_%H%M)}"; exit 0 ;;
  shell)  milo_need_running; exec $DC exec ros bash ;;
  build)  milo_need_running; exec $DC exec ros bash -ic 'cd /ros2_ws && colcon build --symlink-install' ;;
  stop)   $DC down; exit 0 ;;
  imagen) milo_imagen; exit 0 ;;
  # Navegación (ver sim.sh): ir a ubicaciones con nombre / levantar Nav2 con un mapa guardado.
  ir)     milo_need_running; shift; exec $DC exec ros bash -ic "ros2 run andesrobot_navigation ir_a $*" ;;
  nav)    [ -f "ros2_ws/src/andesrobot_slam/maps/$2.yaml" ] || { echo "[milo] Uso: ./robot.sh nav <mapa>  (no existe ros2_ws/src/andesrobot_slam/maps/$2.yaml)"; exit 1; } ;;
  camara)
    # Antes de levantar nada, revisar la cámara. lsusb -d filtra por vendedor:producto y da
    # "Bus 003 Device 006: ...": sed lo convierte en /dev/bus/usb/003/006, el archivo que abre el driver.
    camara_usb="$(lsusb -d 2bc5:0614 | sed -E 's#^Bus ([0-9]+) Device ([0-9]+).*#/dev/bus/usb/\1/\2#')"
    [ -n "$camara_usb" ] || { echo "[milo] No encuentro la Gemini (2bc5:0614). Revisa el cable USB."; exit 1; }
    # -w = "puedo escribir": sin la regla udev solo puede root, y el driver fallaría con OB_USB_STATUS_ACCESS.
    [ -w "$camara_usb" ] || { echo "[milo] Sin permiso sobre $camara_usb. Instala la regla: ver docker/udev/README.md"; exit 1; }
    milo_up
    # shift quita la palabra "camara"; lo que queda (alineada:=true) va al launch.
    shift
    exec $DC exec ros bash -ic "ros2 launch andesrobot_arm camara_real.launch.py $*" ;;
  brazo)
    # Brazo real: el Arduino del brazo + robot_state_publisher + MoveIt (brazo_real.launch.py).
    # No necesita lidar ni ruedas. Antes: firmware cargado y el brazo en su pose cero (ver
    # firmware/README.md). Lo que venga después de "brazo" (rviz:=false) va al launch.
    [ -e "$ARDUINO" ] || { echo "[milo] No existe $ARDUINO. Conecta el Arduino, ./robot.sh puertos, o ARDUINO=/dev/ttyUSB0 ./robot.sh brazo"; exit 1; }
    milo_up
    shift
    exec $DC exec ros bash -ic "ros2 launch andesrobot_arm brazo_real.launch.py puerto:=$ARDUINO rviz:=$RVIZ $*" ;;
  brazo-pc)
    # TODO el brazo real con un solo comando, en el PC (Docker), con la Orin por el cable:
    #   1. Si la Orin contesta en $ORIN, arranca ahí el driver del brazo (brazo_real_node con el
    #      Arduino y la seta) por SSH, en segundo plano, y lo apaga al salir. Si ya estaba
    #      corriendo lo deja; si el Arduino lo tiene otro programa (el control de Xbox), avisa y
    #      no lo toca. Sin la Orin sigue igual (RViz y la cámara sirven sin el brazo).
    #   2. Aquí: robot_state_publisher, MoveIt + RViz (marcador), los sliders, la ventana de
    #      grabar y reproducir, y, si la cámara de la pinza está enchufada a este PC, la cámara
    #      con la detección del modelo del equipo y una ventana para ver sus canales.
    # Si el Arduino del brazo está enchufado a ESTE PC, usa ese y no la Orin (ver abajo).
    # Antes: el brazo en la pose de arranque y el Arduino en 0 (Y en el control; paso 9 de
    # firmware/README.md). Lo que venga después de "brazo-pc" va al launch (moveit:=false...).
    milo_up
    shift
    orin_driver=0
    # ¿El Arduino del brazo está enchufado a ESTE PC? (Plan B del 27-nov-2026: los USB de la Orin
    # dejaron de darle corriente.) Se reconoce por su chip: CH340 con producto "USB2.0-Serial"
    # (el de la hoverboard dice "USB Serial"). Si está aquí, todo corre en este PC, SIN la seta
    # (la seta se lee por un pin de la Orin): alguien tiene que estar listo para cortar los 24 V.
    arduino_local=""
    [ -e "$ARDUINO" ] && arduino_local="$ARDUINO"
    for d in /dev/ttyUSB* /dev/ttyACM*; do
      [ -n "$arduino_local" ] && break
      [ -e "$d" ] || continue
      udevadm info -q property -n "$d" 2>/dev/null | grep -q '^ID_MODEL=USB2.0-Serial$' && arduino_local="$d"
    done
    if [ -n "$arduino_local" ]; then
      echo "[milo] Arduino del brazo en ESTE PC ($arduino_local): todo corre aquí, SIN seta de emergencia."
      camara_usb=false
      camara_dev="$(lsusb -d 2bc5:0614 | sed -E 's#^Bus ([0-9]+) Device ([0-9]+).*#/dev/bus/usb/\1/\2#')"
      if [ -n "$camara_dev" ] && [ -w "$camara_dev" ]; then camara_usb=true
      else echo "[milo] La cámara de la pinza no está enchufada a este PC: sigo sin cámara."; fi
      exec $DC exec ros bash -ic "ros2 launch andesrobot_arm brazo_real.launch.py parte:=todo puerto:=$arduino_local rviz:=$RVIZ sliders:=true rutina:=true camara_usb:=$camara_usb $*"
    fi
    if ping -c 1 -W 1 "$ORIN" >/dev/null 2>&1; then
      # Una sola línea de bash en la Orin: si nuestro driver ya corre, nada; si el puerto lo tiene
      # otro programa, avisar; si no, arrancarlo desacoplado (setsid nohup) con log.
      salida=$(ssh -o BatchMode=yes -o ConnectTimeout=4 "milo@$ORIN" "
        if pgrep -f '[b]razo_real_node' >/dev/null; then echo YA;
        elif fuser '$ORIN_PUERTO' >/dev/null 2>&1; then echo OCUPADO;
        else source /opt/ros/humble/setup.bash && source ~/andes_ws/install/setup.bash &&
             export ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0 &&
             setsid nohup ros2 launch andesrobot_arm brazo_real.launch.py parte:=driver \
               seta_linea:=144 puerto:=$ORIN_PUERTO > ~/andes_ws/driver.log 2>&1 < /dev/null &
             echo ARRANCADO; fi" 2>&1) || salida="SSH: $salida"
      case "$salida" in
        *ARRANCADO*) orin_driver=1; echo "[milo] Driver del brazo arrancado en la Orin ($ORIN), log en ~/andes_ws/driver.log" ;;
        *YA*)        echo "[milo] El driver del brazo ya estaba corriendo en la Orin." ;;
        *OCUPADO*)   echo "[milo] OJO: en la Orin el Arduino lo tiene otro programa (¿el control de Xbox?). Ciérralo y vuelve a correr esto." ;;
        *)           echo "[milo] No pude arrancar el driver en la Orin: $salida" ;;
      esac
    else
      echo "[milo] La Orin ($ORIN) no contesta por el cable: sigo solo con el PC (sin el brazo)."
    fi
    # Al salir (Ctrl+C), apagar el driver de la Orin si lo arrancamos nosotros.
    if [ "$orin_driver" = 1 ]; then
      trap 'ssh -o BatchMode=yes "milo@$ORIN" "pkill -INT -f \"[b]razo_real.launch.py\"" && echo "[milo] Driver de la Orin apagado."' EXIT
    fi
    # La cámara de la pinza enchufada a este PC (y con permiso, regla udev): con detección.
    camara_usb=false
    camara_dev="$(lsusb -d 2bc5:0614 | sed -E 's#^Bus ([0-9]+) Device ([0-9]+).*#/dev/bus/usb/\1/\2#')"
    if [ -n "$camara_dev" ] && [ -w "$camara_dev" ]; then camara_usb=true
    else echo "[milo] La cámara de la pinza no está enchufada a este PC: sigo sin cámara."; fi
    $DC exec ros bash -ic "ros2 launch andesrobot_arm brazo_real.launch.py parte:=pc rviz:=$RVIZ sliders:=true rutina:=true camara_usb:=$camara_usb $*" ;;
  # Sin palabra: sigue abajo a levantar a Milo.
  xbox)
    # Teleop con el control de Xbox, el mismo que el equipo usa en la Jetson (ícono "MILO teleop"):
    # joystick derecho + RT = brazo y garra (A cambia de articulación), joystick izquierdo + LB =
    # ruedas, Y = home, B = parar todo. Corre en ESTE PC, dentro del contenedor, con el Arduino del
    # brazo y el hoverboard enchufados aquí (script: drivers/brazo_driver/scripts/milo_teleop.sh).
    #   - SIN seta de emergencia (SETA=-1): la seta se lee por un pin de la Jetson, que aquí no
    #     existe. Para parar: botón B, soltar RT/LB, o cortar la energía.
    #   - Ruedas: solo si existe $HOVER (por defecto /dev/hoverboard). Sin regla udev:
    #     HOVER=/dev/ttyUSB1 ./robot.sh xbox. Si no existe, abre solo el brazo y avisa.
    #   - No puede correr a la vez que brazo / brazo-pc: los dos abren el puerto del Arduino.
    #   - El control tiene que estar conectado a este PC (USB o Bluetooth -> /dev/input/js0).
    # Sin HOVER=... y sin /dev/hoverboard: buscar el hoverboard escuchando los puertos.
    if [ ! -e "$HOVER" ] && [ "$2" != solo_brazo ]; then
      echo "[milo] Buscando el hoverboard (unos 3 s)..."
      LIDAR_ANTES="$LIDAR"; eval "$(python3 docker/detectar_puertos.py)"; LIDAR="$LIDAR_ANTES"
      [ -n "$HOVER" ] || { echo "[milo] No encontré el hoverboard (¿encendido?): sigo solo con el brazo."; HOVER=/dev/hoverboard; }
    fi
    milo_up
    shift
    exec $DC exec -e HOVER="$HOVER" -e SETA="${SETA:--1}" ros bash -ic \
      "/ros2_ws/src/drivers/brazo_driver/scripts/milo_teleop.sh $*" ;;
  probar)
    # Prueba automática (pruebas/probar_milo.sh): corre las pruebas de docs/prueba_robot_real.md
    # que se pueden hacer solas y pregunta en la terminal las que necesitan a una persona.
    # Informe en ros2_ws/resultados/pruebas/. Sin etapas: sensores arduino ruedas-lidar camara
    # (nada se mueve). Ver la cabecera del script para las demás.
    milo_up
    shift
    exec bash pruebas/probar_milo.sh "$@" ;;
  revisar)
    # ¿Está andando DE VERDAD el mapeo o la navegación del equipo? Escucha 8 s y dice qué llega:
    # ruedas (/base/odom), lidar (/scan), filtro y mapa (jetson/revisar.py). Que los procesos
    # estén abiertos no alcanza: con el lidar en un hub sin fuente quedó abierto pero mudo.
    milo_need_running
    shift
    exec $DC exec ros bash -ic "python3 /jetson/revisar.py $*" ;;
  equipo|mapear|navegar|ubicar|vidrios)
    # Mapeo y navegación DEL EQUIPO de navegación: el mismo robot.sh que se usa en la Jetson
    # (jetson/robot.sh: milo_mapeo + hoverboard_bridge + rplidar_ros + slam_toolbox + Nav2),
    # corriendo dentro del contenedor de este PC. Todo lo que venga después de "equipo" se le pasa
    # tal cual, así que los comandos son los de la Jetson:
    #   ./robot.sh equipo                  levanta MILO y empieza a mapear   (atajo: ./robot.sh mapear)
    #   ./robot.sh equipo teleop           manejar: Xbox (LB + stick izq.) o teclado
    #   ./robot.sh equipo mapa <nombre>    guardar el mapa en jetson/mapas/
    #   ./robot.sh equipo navegar [mapa]   navegación autónoma (AMCL + Nav2)  (atajo: ./robot.sh navegar)
    #   ./robot.sh equipo ubicar [mapa]    ubicar a MILO en el mapa           (atajo: ./robot.sh ubicar)
    #   ./robot.sh equipo vidrios [mapa]   zonas prohibidas por vidrio        (atajo: ./robot.sh vidrios)
    #   ./robot.sh equipo driver | detener | panel | rviz | ayuda
    # OJO: "./robot.sh mapa" y "./robot.sh nav" (sin "equipo") son los del stack propio del repo
    # (andesrobot_slam / andesrobot_navigation), con otros mapas; no mezclarlos.
    # Diferencias con la Jetson:
    #   - SIN seta de emergencia (MILO_SETA_LINEA=-1): se lee por un pin de la Jetson. Para parar:
    #     soltar LB, Ctrl+C, ./robot.sh equipo detener, o cortar la energía. Con SETA=144 se activa.
    #   - Puertos: si no pasas HOVER=... LIDAR=..., se detectan solos (docker/detectar_puertos.py:
    #     los dos adaptadores son idénticos y ttyUSB0/1 se intercambian al reenchufar).
    #   - Sin el tf2_ros parchado (jetson/parches): la imagen trae otra versión de tf2_ros. Si RViz
    #     o AMCL se congelan, es ese problema conocido (ver jetson/parches/README.md).
    [ "$1" = equipo ] && shift
    [ "$1" = mapear ] && shift
    case "${1:-}" in
      ""|navegar|driver|panel)
        # Estos abren los puertos (el panel, al pulsar sus botones): usar los que diste, o
        # detectarlos escuchando cada uno.
        if [ ! -e "$HOVER" ] || [ ! -e "$LIDAR" ]; then
          echo "[milo] Buscando el hoverboard y el lidar (unos 3 s)..."
          eval "$(python3 docker/detectar_puertos.py)"
          [ -n "$HOVER" ] || echo "[milo] No encontré el HOVERBOARD: ¿está ENCENDIDO? (se apaga solo a los minutos sin uso)"
          [ -n "$LIDAR" ] || echo "[milo] No encontré el RPLIDAR: desenchúfalo y enchúfalo DIRECTO al PC (en un hub sin fuente se cae al arrancar el motor)."
          # Mapear y navegar necesitan los dos; el driver solo, las ruedas; el panel abre igual.
          case "${1:-}" in
            ""|navegar) { [ -n "$HOVER" ] && [ -n "$LIDAR" ]; } || { echo "[milo] Sin eso no se puede mapear ni navegar. No lanzo nada."; exit 1; } ;;
            driver) [ -n "$HOVER" ] || exit 1 ;;
          esac
        fi ;;
    esac
    milo_up
    # Al mapear o navegar: a los 20 s, revisar sola que lleguen las ruedas, el lidar y el mapa, y
    # decirlo en esta misma terminal (jetson/revisar.py). "-T" = sin terminal propia. REVISAR=no
    # lo apaga. Va en segundo plano porque el "exec" de abajo se queda con esta terminal.
    case "${1:-}" in
      ""|navegar)
        [ "${REVISAR:-si}" = si ] && ( sleep 20
          echo; echo "[milo] ===== Revisión automática (./robot.sh revisar la repite) ====="
          $DC exec -T ros bash -ic "python3 /jetson/revisar.py" 2>&1 | grep -v 'job control\|process group'
          echo "[milo] ================================================================"; echo ) & ;;
    esac
    milo_up
    exec $DC exec -e HOVER="$HOVER" -e LIDAR="$LIDAR" -e RVIZ="$RVIZ" -e MILO_SETA_LINEA="${SETA:--1}" \
      -e X="${X:-}" -e Y="${Y:-}" -e YAW="${YAW:-}" ros bash -ic "/jetson/robot.sh $*" ;;
  todo)
    # TODO Milo en ESTE PC y en ESTE contenedor, sin la Jetson: ruedas, lidar, mapeo o navegación
    # del equipo (jetson/robot.sh, lo mismo que "./robot.sh equipo") y el brazo real (MoveIt,
    # sliders, grabar y reproducir y, si está enchufada, la cámara de la pinza con detección).
    #   ./robot.sh todo                 mapear + brazo
    #   ./robot.sh todo navegar [mapa]  navegación autónoma (AMCL + Nav2) + brazo
    # Enchufado a este PC: hoverboard, RPLIDAR, Arduino del brazo y (opcional) la Gemini.
    # Qué cambia respecto de correr las dos cosas por separado:
    #   - UN solo robot_state_publisher, el del brazo (brazo móvil, lift fijo en $LIFT). El del
    #     equipo (brazo plegado) se apaga con MILO_SIN_RSP=1; si no, el brazo saltaría en RViz
    #     entre las dos poses y MoveIt usaría la equivocada. Las ruedas igual se ven: el
    #     robot_state_publisher junta los /joint_states de las ruedas y los del brazo.
    #   - Con la Gemini enchufada, la webcam del equipo se apaga (MILO_CAMARA=false): la Gemini
    #     también es una webcam y el nodo del equipo podría quedarse con ella.
    #   - SIN seta de emergencia (se lee por un pin de la Jetson; este PC no tiene). Para parar:
    #     Ctrl+C (cierra todo) o cortar los 24 V; tener a mano el corte de energía.
    #   - Ctrl+C cierra las dos partes. Antes, como siempre: brazo en la pose de arranque y el
    #     Arduino en 0 (firmware/README.md, paso 9; o "Fijar cero aquí" en los sliders).
    shift
    modo="${1:-}"
    case "$modo" in ""|navegar) ;; *) echo "[milo] Uso: ./robot.sh todo [navegar [mapa]]"; exit 1 ;; esac
    # 1. Puertos. Ruedas y lidar: los que diste, o detectados escuchando (el Arduino no se abre).
    if [ ! -e "$HOVER" ] || [ ! -e "$LIDAR" ]; then
      echo "[milo] Buscando el hoverboard y el lidar (unos 3 s)..."
      eval "$(python3 docker/detectar_puertos.py)"
    fi
    [ -n "$HOVER" ] && [ -e "$HOVER" ] || { echo "[milo] No encontré el HOVERBOARD: ¿está ENCENDIDO?"; exit 1; }
    [ -n "$LIDAR" ] && [ -e "$LIDAR" ] || { echo "[milo] No encontré el RPLIDAR: enchúfalo DIRECTO al PC."; exit 1; }
    # Arduino del brazo: /dev/arduino_brazo (udev) o el CH340 cuyo producto es "USB2.0-Serial".
    arduino_local=""
    [ -e "$ARDUINO" ] && arduino_local="$ARDUINO"
    for d in /dev/ttyUSB* /dev/ttyACM*; do
      [ -n "$arduino_local" ] && break
      [ -e "$d" ] || continue
      udevadm info -q property -n "$d" 2>/dev/null | grep -q '^ID_MODEL=USB2.0-Serial$' && arduino_local="$d"
    done
    [ -n "$arduino_local" ] || { echo "[milo] No encontré el Arduino del brazo (CH340 USB2.0-Serial). Sin brazo usa ./robot.sh equipo."; exit 1; }
    # Cámara de la pinza (opcional).
    camara_usb=false
    camara_dev="$(lsusb -d 2bc5:0614 | sed -E 's#^Bus ([0-9]+) Device ([0-9]+).*#/dev/bus/usb/\1/\2#')"
    if [ -n "$camara_dev" ] && [ -w "$camara_dev" ]; then camara_usb=true
    else echo "[milo] La cámara de la pinza no está (o sin permiso): sigo sin ella."; fi
    webcam=true; [ "$camara_usb" = true ] && webcam=false
    echo "[milo] Ruedas: $HOVER | Lidar: $LIDAR | Brazo: $arduino_local | Cámara pinza: $camara_usb"
    echo "[milo] SIN seta de emergencia: ten a mano el corte de energía."
    milo_up
    # 2. Las dos partes en UNA terminal del contenedor: la del equipo en segundo plano ("&"), el
    #    brazo adelante. El Ctrl+C le llega al brazo; al terminar el brazo (por Ctrl+C o solo), el
    #    "trap ... EXIT" le manda el mismo Ctrl+C (SIGINT) a TODO el grupo de procesos del equipo
    #    ("-$equipo": con el control de trabajos de bash, cada trabajo en segundo plano es un grupo
    #    propio) y "wait" espera a que se apague. OJO: no usar "set +m": sin control de trabajos,
    #    lo que va en segundo plano nace IGNORANDO SIGINT y sus nodos quedan huérfanos (probado).
    #    Al navegar se suma el puente de la acción de navegación (puente_nav): el orquestador de
    #    HRI llama a /nav/navigate_to_pose y el Nav2 del equipo la ofrece como /navigate_to_pose;
    #    el puente pasa las metas de un nombre al otro. Al mapear no hace falta ("true" = nada).
    shift || true
    puente=true
    [ "$modo" = navegar ] && puente="ros2 run andesrobot_navigation puente_nav"
    exec $DC exec -e HOVER="$HOVER" -e LIDAR="$LIDAR" -e RVIZ="$RVIZ" -e MILO_SETA_LINEA=-1 \
      -e MILO_SIN_RSP=1 -e MILO_CAMARA="$webcam" -e X="${X:-}" -e Y="${Y:-}" -e YAW="${YAW:-}" \
      ros bash -ic "/jetson/robot.sh $modo $* & equipo=\$!
        $puente & puente=\$!
        trap 'kill -INT -- -\$equipo -\$puente 2>/dev/null; wait \$equipo' EXIT
        sleep 3
        ros2 launch andesrobot_arm brazo_real.launch.py parte:=todo puerto:=$arduino_local \
          lift:=${LIFT:--0.047} rviz:=$RVIZ sliders:=true rutina:=true camara_usb:=$camara_usb" ;;
  "") ;;
  # Opción desconocida: mostrar ayuda.
  *) sed -n '2,26p' "$0"; exit 1 ;;
esac

# Antes de arrancar, revisar que el lidar y el hoverboard estén conectados.
# Si falta alguno, es mejor no arrancar a medias (sin lidar el filtro no deja moverse;
# sin hoverboard ros2_control falla).
for p in "$LIDAR" "$HOVER"; do
  [ -e "$p" ] || { echo "[milo] No existe $p. Revisa la conexión, ./robot.sh puertos, o usa LIDAR=... HOVER=... ./robot.sh"; exit 1; }
done

# Levantar el contenedor (con USB) y compilar si es la primera vez.
milo_up
echo
echo "[milo] Milo arrancando (lidar $LIDAR, hoverboard $HOVER). En otra terminal:  ./robot.sh teleop"
echo "[milo] Guardar el mapa:  ./robot.sh mapa <nombre>      (RViz: $RVIZ)"
echo
# Navegación autónoma: AMCL + Nav2 sobre el mapa guardado (robot_navigation.launch.py).
if [ "$1" = "nav" ]; then
  echo "[milo] Navegación con el mapa $2. Otra terminal: ./robot.sh ir --lista / ./robot.sh ir <lugar>"
  exec $DC exec ros bash -ic "ros2 launch andesrobot_bringup robot_navigation.launch.py map:=/ros2_ws/src/andesrobot_slam/maps/$2.yaml lidar_port:=$LIDAR hoverboard_port:=$HOVER rviz:=$RVIZ"
fi
# Lanzar a Milo (ver andesrobot_bringup/launch/robot_mapping.launch.py) pasándole los puertos
# y si abrir RViz.
exec $DC exec ros bash -ic "ros2 launch andesrobot_bringup robot_mapping.launch.py lidar_port:=$LIDAR hoverboard_port:=$HOVER rviz:=$RVIZ"
