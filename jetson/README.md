# milo_ws · mapeo y navegación de MILO físico

Workspace mínimo para armar el mapa 2D con MILO real y después navegar solo sobre ese mapa:
ruedas (hoverboard), RPLIDAR C1, slam_toolbox y Nav2 (+ webcam opcional). Corre directo en la Jetson de MILO (JetPack 6 = Ubuntu 22.04, ROS 2 Humble), sin Docker.

```
hoverboard_bridge ──► /base/odom + TF odom → base_footprint
rplidar_node      ──► /scan ──► filtro_lidar ──► /scan_filtered ──► slam_toolbox ──► /map + TF map → odom
robot_state_publisher (URDF de Estructura, brazo fijo) ──► TF base_footprint → laser
teleop_twist_keyboard ──► /cmd_vel ──► hoverboard_bridge
camara (webcam USB)   ──► /webcam/image_raw   (panel "Camara" de RViz, solo al mapear)
```

## Instalar (una vez, en la Jetson de MILO)

```bash
unzip milo_ws.zip
cd milo_ws
bash instalar.sh
sudo reboot        # solo si instalar.sh lo pide
```

`instalar.sh` instala ROS 2 Humble si falta, los paquetes del mapeo, los permisos de USB y GPIO,
el overlay de la seta (pregunta antes, porque toca el arranque de la Jetson y deja respaldo) y
compila todo. No hay que bajar nada más: el zip
trae todo.

| Carpeta | Qué es | De dónde viene |
|---|---|---|
| `ros2_ws/src/milo_mapeo` | launch, filtro del lidar, SLAM y RViz | Navegación |
| `ros2_ws/src/externos/milo_base_driver` | driver de las ruedas (`hoverboard_bridge`), calibración y seta | [Estructura](https://github.com/AndesRobot-Oficial/Structure-Embedded-Systems_MILO), 16-11-2026 |
| `ros2_ws/src/externos/milo_description` | URDF de MILO (`andesrobot_description`) | [Estructura](https://github.com/AndesRobot-Oficial/Structure-Embedded-Systems_MILO), 16-11-2026 |
| `ros2_ws/src/externos/rplidar_ros` | driver del RPLIDAR C1 | [Slamtec, rama ros2](https://github.com/Slamtec/rplidar_ros/tree/ros2) |
| `parches/src/tf2_ros` | tf2_ros de Humble con un deadlock corregido (ver abajo) | [geometry2 humble](https://github.com/ros2/geometry2), 404b722 + parche |

Si Estructura cambia su driver o la calibración, se reemplaza su carpeta en `externos/` y se
corre `./robot.sh build`.

## Mapear

| Terminal | Comando | Qué hace |
|:-:|---|---|
| 1 | `./robot.sh` | levanta MILO y empieza el SLAM  |
| 2 | `./robot.sh teleop` | manejar con el teclado |
| 3 | `./robot.sh mapa casa` | guardar el mapa, **antes** de cerrar la terminal 1 |

Queda en `mapas/`: `casa.pgm` + `casa.yaml` (para AMCL/Nav2) y `casa.posegraph` + `casa.data`
(el grafo de slam_toolbox, para seguir el mapa o localizarse después).

**Teleop:** `i` adelante, `,` atrás, `j`/`l` girar, `k` frenar, `z` más lento. Mantén la tecla
apretada: si el driver deja de recibir comandos 0,5 s, frena solo. Para mapear, baja la velocidad
con `z` hasta ~0,2–0,3 m/s y gira despacio; pasa dos veces por los mismos lugares para que el
mapa cierre.

**Seta:** después de presionarla y soltarla, MILO sigue frenado hasta `./robot.sh liberar`.

**RViz:** si el computador de MILO tiene pantalla se abre solo. Desde otro PC de la misma red
(mismo `ROS_DOMAIN_ID`) que tenga ROS 2 Humble: descomprimir el mismo zip, `./robot.sh build` y
`./robot.sh rviz`.

**Puertos:** el hoverboard se busca en `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` y el
lidar como el adaptador CP210x de Slamtec, sin reglas udev. Si no los encuentra:
`./robot.sh puertos` y `LIDAR=... HOVER=... ./robot.sh`.

**Apagar:** `Ctrl+C` en la terminal 1.

## Antes del primer mapa, revisar

1. En RViz (Fixed Frame `base_footprint`): una pared que está **delante** de MILO tiene que
   aparecer delante en el scan. Si sale al revés, el frame `laser` del URDF no calza con el
   lidar real.
2. Avanzar 1 m con el teleop: `/base/odom` tiene que marcar ~1 m y el scan no debe "correrse".
3. El filtro (`config/filtro_lidar.yaml`) recorta ±27° atrás (caja trasera, columna y
   electrónica: el robot tapa ~−20°..+22°, medido el 17-11-2026). Ese es el **punto ciego** del
   lidar: por eso la navegación nunca anda marcha atrás. Si cambian las carcasas, re-medir.

## Navegar sola (Nav2 sobre un mapa guardado)

| Terminal | Comando | Qué hace |
|:-:|---|---|
| 1 | `./robot.sh navegar mapa2` | base + lidar + AMCL + Nav2 + RViz (sin SLAM: el mapa es fijo) |
| 2 | `./robot.sh ubicar` | busca dónde está MILO en el mapa (compara el scan con todo el mapa, ~1-3 min) y se lo pasa a AMCL |
| 3 | `./robot.sh teleop` | (opcional) teclado de respaldo: **gana sobre Nav2** mientras tocas teclas |

Sin nombre de mapa usa el último guardado. En vez de `ubicar` también sirve "2D Pose Estimate" en
RViz (clic donde está MILO y arrastrar hacia donde mira). Revisar que los puntos rojos del lidar
caigan sobre las paredes negras **antes** de dar metas. Metas: **"2D Goal Pose"** en RViz; antes
de que se mueva aparece la ruta celeste: si no te convence, seta.

```
controller (RPP → DWB) ─► velocity_smoother ─► collision_monitor ─► twist_mux ─► /cmd_vel ─► driver
                                                teleop (/cmd_vel_teleop) ──┘ (prioridad)
```

Config en `ros2_ws/src/milo_mapeo/config/nav2_milo.yaml` (cada valor comentado). Primera prueba
del 17-11-2026: varias metas de 5-20 m seguidas en el edificio, todas logradas.

**Seguridad (el lugar tiene muchos vidrios):**
- **0.2 m/s y 0.4 rad/s**, nunca marcha atrás (punto ciego), la recuperación no gira ni retrocede
  (`config/bt_milo.xml`).
- **Zonas de vidrio prohibidas**: el lidar atraviesa el vidrio y en el mapa quedan "abanicos" de
  rayos libres detrás. `./robot.sh vidrios mapa2` los detecta y genera `mapas/mapa2_keepout.*`
  (se genera solo la primera vez que navegas un mapa). Ver `mapas/mapa2_keepout_vista.png`
  (rojo = prohibido). **No detecta** un vidrio que no tenga rayos detrás: no des metas cerca de
  vidrios que no veas en rojo.
- El planificador no cruza zonas desconocidas; `collision_monitor` frena si algo queda a < 15 cm
  por delante y va a la mitad a < 45 cm (no ve vidrio, sí personas y sillas).
- La seta corta todo, siempre.

## Cámara

La webcam (hoy Logitech C920e; sirve cualquier webcam USB) se publica en `/webcam/image_raw` y se ve en el panel "Camara" de RViz
al mapear (`./robot.sh`). Se busca sola en `/dev/v4l/by-id/` (`camera_device:=auto`; se puede fijar una ruta) y se reconecta sola si se desconecta.
Sin cámara: `ros2 launch milo_mapeo mapeo.launch.py camera:=false ...`. En navegación viene
apagada por defecto. **Conectarla directo a la Jetson, no por un hub USB sin fuente**: el
17-11-2026 un hub se cayó por falta de corriente y arrastró al adaptador del hoverboard.

## Problemas conocidos

- **RViz o AMCL se congelan** (RViz no dibuja; AMCL deja de publicar `map → odom`): es un
  deadlock de `tf2_ros` en ROS 2 Humble (incluso en la última versión, 0.25.24). Está **parchado**
  en `parches/` y `robot.sh` lo usa para todos los nodos. Detalle en `parches/README.md`.
  `./robot.sh build` lo compila si falta (~1.5 min). Si se lanza algo sin `robot.sh`, no lo usa.
- **El adaptador USB del hoverboard (CH340) se cuelga** ("Puerto serie perdido", y en el kernel
  `urb stopped: -32`): el robot frena (falla segura). Desenchufar y enchufar el USB del CH340; si
  el driver no vuelve, relanzar. **Después hay que volver a ubicar** (`./robot.sh ubicar`): al
  reiniciar el driver la odometría vuelve a cero y AMCL se pierde. Revisar cable/puerto USB.
- **La placa del hoverboard se apaga sola** si queda quieta un rato: el driver queda "sin datos";
  encenderla y se reconecta solo.
