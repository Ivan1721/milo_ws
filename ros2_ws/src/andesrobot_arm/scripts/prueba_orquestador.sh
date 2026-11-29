#!/bin/bash
# Prueba de comunicación ENTRE GRUPOS, sin el robot: el orquestador de HRI (el de verdad, bajado de
# su repositorio) contra el brazo de este repo (rutina_node + brazo_real_node + Arduino falso).
#
# En palabras simples: el orquestador es el programa de HRI que dirige el reto ("ve a la puerta",
# "registra al invitado", "agarra el Red Bull", "entrégalo", "recibe la bolsa"). A cada grupo le
# habla por tópicos con nombre y tipo fijos (su hri_orchestrator/config/topicos.yaml). Si un
# nombre o un tipo no coincide, el orquestador espera, se le acaba el tiempo y sigue con un aviso:
# el reto "corre" pero el robot no hace esa parte. Esta prueba corre el reto ENTERO y dice, pedido
# por pedido, si el brazo contestó.
#
# Quién es quién en la prueba:
#   - orquestador ............ el de HRI, sin cambios (task_orchestrator_node)
#   - voz, oído, LLM y BERT .. scripts/hri_falso.py (respuestas fijas; no hay micrófono ni modelos)
#   - Navegación y Visión .... el simulador de HRI (simulador_equipos), con SU parte de la garra
#                              desviada a /sim/garra/... para que NO conteste por el brazo, y su
#                              navegación con el nombre del Nav2 real (/navigate_to_pose)
#   - puente_nav ............. el nuestro: /nav/navigate_to_pose (HRI) -> /navigate_to_pose
#   - Brazo y garra .......... los nuestros de verdad: rutina_node + brazo_real_node, con el
#                              Arduino falso (arduino_falso) en vez de la placa
#
# Uso (en el PC, con el contenedor arriba: ./sim.sh shell o ./robot.sh ... en otra terminal):
#   bash ros2_ws/src/andesrobot_arm/scripts/prueba_orquestador.sh
#   HRI=/otra/carpeta/Human-Robot-Interaction bash .../prueba_orquestador.sh   # otra copia de HRI
# Corre en el dominio de ROS 9 (DOMINIO=...), para no mezclarse con nada que esté andando.
# Tarda ~2 min. Termina con una línea OK o FALLO por cada pedido y sale con 0 solo si todo es OK.
# Abre un momento la ventana "grabar y reproducir" (rutina_node la necesita).
set -u
DOMINIO="${DOMINIO:-9}"
CONTENEDOR="${CONTENEDOR:-milo}"

if [ "${1:-}" != dentro ]; then
  # ---------- Parte 1: en el PC. Lleva el código de HRI al contenedor y se llama adentro. ----------
  HRI="${HRI:-$HOME/milo_equipos/Human-Robot-Interaction}"
  if [ ! -d "$HRI/hri_orchestrator" ]; then
    echo "[prueba] Bajando el repositorio de HRI a $HRI ..."
    mkdir -p "$(dirname "$HRI")"
    git clone -q --depth 1 https://github.com/AndesRobot-Oficial/Human-Robot-Interaction.git "$HRI" \
      || { echo "[prueba] No pude bajarlo (¿internet?)."; exit 1; }
  fi
  docker ps --format '{{.Names}}' | grep -qx "$CONTENEDOR" \
    || { echo "[prueba] El contenedor $CONTENEDOR no está arriba (./sim.sh shell lo levanta)."; exit 1; }
  echo "[prueba] HRI: $(git -C "$HRI" log -1 --format='%h del %ad' --date=short)"
  # Se copia a /tmp del contenedor (no a ros2_ws/src: es código de otro grupo, no se versiona aquí).
  docker exec "$CONTENEDOR" bash -c 'rm -rf /tmp/hri_ws && mkdir -p /tmp/hri_ws/src'
  docker cp -q "$HRI/hri_orchestrator" "$CONTENEDOR:/tmp/hri_ws/src/hri_orchestrator"
  exec docker exec -e ROS_DOMAIN_ID="$DOMINIO" "$CONTENEDOR" \
    bash /ros2_ws/src/andesrobot_arm/scripts/prueba_orquestador.sh dentro
fi

# ---------- Parte 2: dentro del contenedor. ----------
set +u; source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash; set -u
LOGS=/tmp/prueba_orquestador; rm -rf "$LOGS"; mkdir -p "$LOGS"
echo "[prueba] Compilando hri_orchestrator en /tmp/hri_ws (fuera de ros2_ws) ..."
(cd /tmp/hri_ws && colcon build --packages-select hri_orchestrator > "$LOGS/build.log" 2>&1) \
  || { echo "[prueba] FALLO: no compila hri_orchestrator (ver $LOGS/build.log)"; exit 1; }
set +u; source /tmp/hri_ws/install/setup.bash; set -u

# Config del SIMULADOR: la misma de HRI, pero su garra habla por /sim/garra/... (así Navegación y
# Visión son simuladas y la garra es la nuestra). El orquestador usa la config original, intacta.
CFG=/tmp/hri_ws/src/hri_orchestrator/config
SIM="$LOGS/config_simulador"; cp -r "$CFG" "$SIM"
sed -i 's#nombre: /garra/#nombre: /sim/garra/#' "$SIM/topicos.yaml"
# Y su Navegación contesta por /navigate_to_pose, que es el nombre con que la ofrece el Nav2 de
# verdad (milo_mapeo); el orquestador sigue llamando a /nav/navigate_to_pose. Entre los dos va
# nuestro puente (andesrobot_navigation puente_nav), el mismo que lanza "./robot.sh todo navegar".
sed -i 's#nombre: /nav/navigate_to_pose#nombre: /navigate_to_pose#' "$SIM/topicos.yaml"

# Rutinas de prueba: una por cada cosa que va a pedir el orquestador (movimientos cortos cerca
# de la pose de arranque). Los nombres de archivo son las CLASES que manda HRI (su nombres.yaml).
RUTINAS="$LOGS/rutinas"; mkdir -p "$RUTINAS"
python3 - "$RUTINAS" <<'EOF'
import sys
from andesrobot_arm.rutina import guardar, guardar_retraida, nuevo_punto
carpeta = sys.argv[1]
base = [-1.57, -1.57, 0.0, 1.57, 1.57, 0.0]            # pose de arranque (brazo_real.yaml)
abierta, cerrada = 0.016, -0.007


def mover(j2, garra, nombre):
    return nuevo_punto([base[0], base[1] + j2] + base[2:], garra, nombre)


agarre = [mover(0.10, abierta, 'arriba'), mover(0.20, abierta, 'bajar'),
          mover(0.20, cerrada, 'cerrar')]
for clase in ('redbull_can', 'bag'):
    guardar(f'{carpeta}/{clase}.yaml', agarre, nota='prueba_orquestador.sh')
guardar(f'{carpeta}/entregar.yaml', [mover(0.15, cerrada, 'estirar')], nota='prueba')
guardar_retraida(f'{carpeta}/retraida.yaml', [base[0] - 0.05] + base[1:])
EOF

PIDS=()
lanzar() {   # lanzar <log> <comando...>: en segundo plano, con su log, y anota el PID
  local log="$1"; shift
  setsid "$@" > "$LOGS/$log.log" 2>&1 &
  PIDS+=($!)
}
cerrar() {   # apagar todo lo lanzado (cada uno es su propio grupo de procesos, por el setsid)
  for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
  sleep 3
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
}
trap cerrar EXIT

echo "[prueba] Levantando brazo (Arduino falso), simulador de Navegación/Visión y voz falsa ..."
lanzar arduino ros2 run andesrobot_arm arduino_falso
sleep 2
lanzar brazo ros2 launch andesrobot_arm brazo_real.launch.py parte:=driver puerto:=/tmp/arduino_falso
lanzar rutina ros2 run andesrobot_arm rutina_node --ros-args -p carpeta:="$RUTINAS" \
  -p velocidad:=0.5 -p espera_entrega:=1.0
lanzar puente ros2 run andesrobot_navigation puente_nav
lanzar voz python3 /ros2_ws/src/andesrobot_arm/scripts/hri_falso.py
lanzar simulador ros2 run hri_orchestrator simulador_equipos --ros-args \
  -p carpeta_config:="$SIM" -p demora_s:=1.0
sleep 8
echo "[prueba] Corriendo el reto entero con el orquestador de HRI (hasta 4 min) ..."
lanzar orquestador ros2 run hri_orchestrator task_orchestrator_node --ros-args \
  -p esperar_timbre:=false -p auto_iniciar:=true
ORQ="$LOGS/orquestador.log"
for _ in $(seq 240); do
  grep -q 'reto terminado\|el reto se detuvo' "$ORQ" 2>/dev/null && break
  sleep 1
done

echo
echo "===== Lo que fue diciendo el orquestador ====="
grep -o '\[estado\].*\|no confirmo.*\|no responde.*\|rechazo.*\|el reto se detuvo.*' "$ORQ"
echo
echo "===== Resultado ====="
fallos=0
revisar() {   # revisar <texto> <veces esperadas> <patrón> <archivo>
  local n; n=$(grep -c "$3" "$4" 2>/dev/null); n=${n:-0}
  if [ "$n" -ge "$2" ]; then echo "OK     $1 ($n de $2)"
  else echo "FALLO  $1 ($n de $2)"; fallos=$((fallos + 1)); fi
}
sin() {       # sin <texto> <patrón>: el orquestador NO tiene que haberse quejado de eso
  if grep -q "$2" "$ORQ"; then echo "FALLO  $1"; fallos=$((fallos + 1)); else echo "OK     $1"; fi
}
revisar "el reto llegó al final"                         1 'reto terminado' "$ORQ"
revisar "brazo: recibió agarrar redbull_can"             2 'agarrar "redbull_can"' "$LOGS/rutina.log"
revisar "brazo: avisó tiene_objeto = True (2 + bolsa)"   3 'tiene_objeto = True' "$LOGS/rutina.log"
revisar "brazo: avisó entregado = True"                  2 'entregado = True' "$LOGS/rutina.log"
revisar "brazo: recibió proceder (bolsa)"                1 'agarrar "bag"' "$LOGS/rutina.log"
sin "orquestador: la garra confirmó el objeto"           'Garra no confirmo que tiene el objeto'
sin "orquestador: la entrega se confirmó"                'entrega sin confirmar'
sin "orquestador: la garra confirmó la bolsa"            'Garra no confirmo que tiene la bolsa'
revisar "puente de navegación: metas que llegaron"        8 'Llegó' "$LOGS/puente.log"
sin "orquestador: Navegación (simulada) contestó"        'no llego a\|Navegacion no responde'
sin "orquestador: Visión (simulada) contestó"            'Vision no confirmo'
echo
echo "Logs completos: $LOGS/*.log (dentro del contenedor)"
[ "$fallos" = 0 ] && echo "[prueba] TODO OK" || echo "[prueba] $fallos FALLO(S)"
exit "$fallos"
