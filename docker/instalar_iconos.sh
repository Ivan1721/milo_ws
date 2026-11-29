#!/usr/bin/env bash
# Crea en el escritorio de ESTE PC los íconos para manejar a MILO con doble clic (como los que
# tiene la Jetson). Se corre una vez:   docker/instalar_iconos.sh
# Cada ícono abre una terminal y corre un comando de robot.sh; ahí mismo se ven los mensajes y,
# a los 20 s, la revisión automática (ruedas, lidar, mapa). Cerrar la terminal = apagar eso.
#   MILO mapear    ./robot.sh mapear        ruedas + lidar + slam_toolbox + RViz (stack del equipo)
#   MILO panel     ./robot.sh equipo panel  panel de botones del equipo (mapear, navegar, ...)
#   MILO Xbox      ./robot.sh xbox          control de Xbox: brazo + garra + ruedas
# Los puertos del hoverboard y del lidar se detectan solos en cada arranque.
set -e
RAIZ="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"   # carpeta milo_ws
ESCRITORIO="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
mkdir -p "$ESCRITORIO" "$HOME/.local/share/applications"

icono() {  # icono <archivo> <nombre> <comentario> <argumentos de robot.sh> <ícono>
  for destino in "$ESCRITORIO/$1.desktop" "$HOME/.local/share/applications/$1.desktop"; do
    cat > "$destino" <<DESK
[Desktop Entry]
Type=Application
Name=$2
Comment=$3
Exec="$RAIZ/docker/lanzar.sh" $4
Path=$RAIZ
Icon=$5
Terminal=true
Categories=Utility;
DESK
    chmod +x "$destino"
  done
  # GNOME solo deja lanzar con doble clic los íconos marcados como confiables.
  gio set "$ESCRITORIO/$1.desktop" metadata::trusted true 2>/dev/null || true
  echo "  $ESCRITORIO/$1.desktop  ->  ./robot.sh $4"
}

echo "Íconos de MILO:"
icono milo_mapear "MILO mapear" "Ruedas + lidar + SLAM + RViz (mapeo del equipo)" "mapear" applications-science
icono milo_panel "MILO panel" "Panel de botones: mapear, guardar mapa, navegar, ubicar, detener" "equipo panel" applications-engineering
icono milo_xbox "MILO Xbox" "Control de Xbox: brazo + garra + ruedas" "xbox" input-gaming
echo "Listo. Si un ícono no abre con doble clic: clic derecho -> Permitir lanzar."
