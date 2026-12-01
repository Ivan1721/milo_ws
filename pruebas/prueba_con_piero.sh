#!/bin/bash
# El reto de la integración de Visión (repo Computer_Vision-Piero, "Entrega 3 · Parte 1") con
# NUESTRO brazo en vez de la garra simulada que trae esa guía. Sin el robot.
#
# En palabras simples: Piero armó una prueba del reto entero: Milo navega en Gazebo por la casa,
# el orquestador de HRI (su copia) recibe a dos invitados, busca el objeto girando y pide a la
# garra que lo agarre y lo entregue, y al final pide la bolsa. En su guía la garra es simulada
# (contesta "listo" sola). Aquí esa parte la hace nuestro brazo de verdad: rutina_node (las rutinas
# grabadas) + brazo_real_node con el Arduino falso. Si todo calza, el reto termina con
# "LISTO: entregas confirmadas 2/2" y "reto terminado", y el brazo contestó cada pedido.
#
# Qué es de quién en la prueba:
#   - Gazebo + Nav2 (con los giros de búsqueda de Piero) .. NUESTRA rama, contenedor milo
#   - orquestador y su script de pedido (texto, sin voz) .. su copia de HRI, contenedor aparte
#   - Visión .......................................... SIMULADA por su simulador (su Visión real
#                                                       necesita a una persona frente a la webcam)
#   - garra ........................................... NUESTRO brazo (la de su simulador se
#                                                       desvía a /sim/garra/... para que calle)
# Dominio de ROS 73 (el de su guía), sin ventanas de Gazebo ni RViz salvo VENTANAS=1. ~6 min.
#
# Uso (con el contenedor milo arriba y sin otra simulación corriendo):
#   bash pruebas/prueba_con_piero.sh            corre todo y cierra al final
#   MANTENER=1 bash pruebas/prueba_con_piero.sh  deja todo abierto para mirar
#   VENTANAS=1 MANTENER=1 bash pruebas/prueba_con_piero.sh   con Gazebo y RViz a la vista
#   bash pruebas/prueba_con_piero.sh limpiar     cierra lo que haya quedado
# Si no está, clona github.com/pierogiomar070707/Computer_Vision-Piero en ~/milo_equipos/
# (fuera de este repo). Registros en <su workspace>/reportes/.
set -u
REPO="${PIERO:-$HOME/milo_equipos/Computer_Vision-Piero}"
if [ ! -d "$REPO/vision_hri_nav_ws" ]; then
  mkdir -p "$(dirname "$REPO")"
  git clone -q https://github.com/pierogiomar070707/Computer_Vision-Piero.git "$REPO" \
    || { echo "No pude bajar el repo de Piero (¿internet?)"; exit 1; }
fi
echo "Repo de Piero: $(git -C "$REPO" log -1 --format='%h del %ad' --date=short)"
P="$REPO/vision_hri_nav_ws"
LOG="$P/reportes"; mkdir -p "$LOG"
D=73
# VENTANAS=1: abre Gazebo y RViz para mirar (en el escritorio del PC); sin eso, todo sin ventanas.
V=false; [ "${VENTANAS:-0}" = 1 ] && V=true
paso() { echo; echo "=== $* ($(date +%H:%M:%S))"; }

limpiar() {
  paso "Limpieza"
  docker rm -f milo-hri-prueba > /dev/null 2>&1
  for pat in milo_nav_vision gzserver arduino_falso brazo_real rutina_node robot_state_publisher; do
    docker exec milo pkill -INT -f "$pat" > /dev/null 2>&1
  done
  sleep 5
  for pat in milo_nav_vision gzserver gzclient arduino_falso brazo_real rutina_node; do
    docker exec milo pkill -KILL -f "$pat" > /dev/null 2>&1
  done
}
[ "${1:-}" = limpiar ] && { limpiar; exit 0; }

paso "1. Gazebo + Nav2 (nuestra rama integracion) en el contenedor milo, dominio $D"
docker exec milo ps -eo stat=,comm= | awk '$2 == "gzserver" && $1 !~ /Z/ {e=1} END {exit !e}' && { echo "Ya hay un gzserver: ./prueba_piero.sh limpiar"; exit 1; }
# Borrar el registro de la corrida anterior: si no, la espera de abajo lo lee y sigue antes de
# tiempo (pasó el 1-dic: "Nav2 activo" al instante, de la corrida anterior).
docker exec milo rm -f /tmp/pp_nav.log
docker cp "$P/config/giro_vision_milo.yaml" milo:/tmp/giro_vision_milo.yaml
docker cp "$P/scripts/configurar_nav2_vision_milo.py" milo:/tmp/configurar_nav2_vision_milo.py
docker cp "$P/scripts/milo_nav_vision.launch.py" milo:/tmp/milo_nav_vision.launch.py
docker exec -d -e ROS_DOMAIN_ID=$D milo bash -c '
  source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash
  python3 /tmp/configurar_nav2_vision_milo.py /ros2_ws/src/andesrobot_navigation/config/nav2_params.yaml \
    /tmp/giro_vision_milo.yaml /tmp/milo-nav-vision.yaml > /tmp/pp_nav.log 2>&1
  exec setsid ros2 launch /tmp/milo_nav_vision.launch.py gazebo_gui:='$V' rviz:='$V' >> /tmp/pp_nav.log 2>&1'
for i in $(seq 120); do
  docker exec milo bash -c 'grep -q "lifecycle_manager_navigation.*Managed nodes are active" /tmp/pp_nav.log && grep -q "lifecycle_manager_persona.*Managed nodes are active" /tmp/pp_nav.log' && break
  sleep 2
done
docker exec milo bash -c 'grep -c "Successfully spawned entity" /tmp/pp_nav.log; grep -m3 "Managed nodes are active" /tmp/pp_nav.log | cut -c1-120'
docker cp milo:/tmp/pp_nav.log "$LOG/navegacion.log" > /dev/null

paso "2. Nuestro brazo: Arduino falso + brazo_real_node + rutina_node con rutinas de prueba"
docker exec -i milo bash -c 'source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash; python3 - /tmp/rutinas_piero' <<'EOF'
import os, sys
from andesrobot_arm.rutina import guardar, guardar_retraida, nuevo_punto
c = sys.argv[1]; os.makedirs(c, exist_ok=True)
base = [-1.57, -1.57, 0.0, 1.57, 1.57, 0.0]
ab, ce = 0.016, -0.007
m = lambda j2, g, n: nuevo_punto([base[0], base[1] + j2] + base[2:], g, n)
agarre = [m(0.10, ab, 'arriba'), m(0.20, ab, 'bajar'), m(0.20, ce, 'cerrar')]
for clase in ('cup', 'bowl', 'spoon', 'bag', 'redbull'):
    guardar(f'{c}/{clase}.yaml', agarre, nota='prueba Piero')
guardar(f'{c}/entregar.yaml', [m(0.15, ce, 'estirar')], nota='prueba Piero')
guardar_retraida(f'{c}/retraida.yaml', [base[0] - 0.05] + base[1:])
print('rutinas en', c, sorted(os.listdir(c)))
EOF
docker exec -d -e ROS_DOMAIN_ID=$D milo bash -c 'source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash; exec setsid ros2 run andesrobot_arm arduino_falso > /tmp/pp_falso.log 2>&1'
sleep 2
docker exec -d -e ROS_DOMAIN_ID=$D milo bash -c 'source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash; exec setsid ros2 launch andesrobot_arm brazo_real.launch.py parte:=driver puerto:=/tmp/arduino_falso > /tmp/pp_driver.log 2>&1'
docker exec -d -e ROS_DOMAIN_ID=$D milo bash -c 'source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash; exec setsid ros2 run andesrobot_arm rutina_node --ros-args -p carpeta:=/tmp/rutinas_piero -p velocidad:=0.5 -p espera_entrega:=1.0 > /tmp/pp_rutina.log 2>&1'

paso "3. Contenedor de HRI (su copia) y su simulador: Visión simulada, garra DESVIADA a /sim/garra"
docker rm -f milo-hri-prueba > /dev/null 2>&1
docker run --detach --rm --name milo-hri-prueba --network host --ipc host \
  --env ROS_DOMAIN_ID=$D --env ROS_LOCALHOST_ONLY=0 \
  --mount "type=bind,source=$P/src/hri,target=/hri-src,readonly" \
  --workdir /tmp --entrypoint /bin/bash milo:humble -c 'mkdir -p /tmp/hri_ws && exec sleep infinity' > /dev/null
docker exec milo-hri-prueba bash -lc 'source /opt/ros/humble/setup.bash; cd /tmp/hri_ws &&
  colcon build --base-paths /hri-src/hri_orchestrator --packages-select hri_orchestrator 2>&1 | tail -2
  cp -r /hri-src/hri_orchestrator/config /tmp/config_sim
  sed -i "s#nombre: /garra/#nombre: /sim/garra/#" /tmp/config_sim/topicos.yaml'
docker exec -d milo-hri-prueba bash -lc 'source /opt/ros/humble/setup.bash; source /tmp/hri_ws/install/setup.bash;
  exec ros2 run hri_orchestrator simulador_equipos --ros-args -p carpeta_config:=/tmp/config_sim \
    -p simular_navegacion:=false -p simular_vision:=true > /tmp/pp_sim.log 2>&1'
sleep 5

paso "4. Su orquestador (dos invitados, barrido con giro de Nav2) y su script de pedido"
docker exec -d milo-hri-prueba bash -lc 'source /opt/ros/humble/setup.bash; source /tmp/hri_ws/install/setup.bash;
  exec ros2 run hri_orchestrator task_orchestrator_node --ros-args -p use_sim_time:=true \
    -p esperar_timbre:=false -p intentos:=1 -p waypoint_puerta:=puerta_sim \
    -p solo_primer_invitado:=false -p barrido_vision:=true -p accion_giro_persona:=/spin_persona \
    > /tmp/pp_orq.log 2>&1'
sleep 6
docker exec -i -e MILO_VISION_REAL=0 -e MILO_SOLO_PRIMERO=0 milo-hri-prueba \
  bash -lc 'source /opt/ros/humble/setup.bash && exec python3 -u -' \
  < "$P/scripts/pedido_prueba_milo.py" 2>&1 | tee "$LOG/pedido.log" | grep -v "^Milo: CAMARA"
# la presentación y la bolsa siguen después de la segunda entrega: esperar el final del reto
for i in $(seq 90); do
  docker exec milo-hri-prueba grep -q 'reto terminado\|reto detenido' /tmp/pp_orq.log && break
  sleep 2
done

paso "5. Resultado"
docker cp milo-hri-prueba:/tmp/pp_orq.log "$LOG/orquestador.log" > /dev/null
docker cp milo:/tmp/pp_rutina.log "$LOG/brazo_rutina.log" > /dev/null
docker cp milo:/tmp/pp_nav.log "$LOG/navegacion.log" > /dev/null
echo "--- estados del orquestador (desde la presentación):"; grep -o '\[estado\].*' "$LOG/orquestador.log" | grep -v CAMARA | sed -n '/presentando/,$p'
echo "--- lo que hizo nuestro brazo:"; grep -o 'Pedido del orquestador.*\|Aviso al orquestador.*\|No llegó.*\|rechaz.*' "$LOG/brazo_rutina.log"
echo "--- sim garra (debe estar callado):"; docker exec milo-hri-prueba grep -c "\[Garra\]" /tmp/pp_sim.log
[ "${MANTENER:-0}" = 1 ] || limpiar
