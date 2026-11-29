#!/usr/bin/env bash
# Lo que corre cada ícono del escritorio (docker/instalar_iconos.sh): robot.sh con los argumentos
# del ícono, desde la carpeta milo_ws, y al terminar deja la terminal abierta hasta pulsar una
# tecla (si no, un error se cerraría con la ventana sin poder leerlo).
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.."
./robot.sh "$@"
echo
read -n1 -rsp "Terminó (código $?). Pulsa una tecla para cerrar..."
