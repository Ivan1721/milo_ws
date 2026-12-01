# Fusión con `milo_completo_20261127.zip` (27-nov-2026)

El zip es la versión combinada del equipo (ver `VERSIONES.md`): el stack de **mapeo y navegación
de MILO físico**, que corre nativo en la Jetson (sin Docker), más el driver del brazo con control
de Xbox. Aquí se anota qué se trajo al repo, dónde quedó y qué se dejó fuera.

## Dónde quedó cada cosa

| Del zip | En el repo | Nota |
|---|---|---|
| `milo_ws/ros2_ws/src/milo_mapeo` | `ros2_ws/src/milo_mapeo` | sin cambios |
| `.../externos/milo_base_driver` (paquete `hoverboard_bridge`) | `ros2_ws/src/externos/milo_base_driver` | sin cambios |
| `.../externos/rplidar_ros` | `ros2_ws/src/externos/rplidar_ros` | sin cambios (driver de Slamtec) |
| `.../externos/milo_description` (paquete `andesrobot_description`) | fusionado en `ros2_ws/src/andesrobot_description` | ver abajo |
| `milo_ws/robot.sh`, `instalar.sh` | `jetson/robot.sh`, `jetson/instalar.sh` | solo cambiaron las rutas |
| `milo_ws/README.md`, `mon_seta.py`, `mapas/`, `parches/`, `respaldos/` | `jetson/` | sin cambios |
| `brazo_milo/` (driver de Xbox + firmware) | **no se copió** | el repo ya tiene una versión más nueva |

## `andesrobot_description`: fusión de tres vías

Dos paquetes con el mismo nombre no pueden convivir en un workspace, así que los cambios del
equipo (16-nov) se mezclaron sobre nuestra versión (rev. 1 del 8-nov + lo del brazo real):

- **Ruedas**: propiedades `wheel_separation` (0.3604), `wheel_radius` y `wheel_width`; los joints
  quedan en el centro de cada llanta (y = ±0.1802). La rueda está físicamente en el mismo lugar
  que antes (malla, colisión e inercia se corrieron lo mismo que el joint).
- **Lidar**: `laser_joint` con yaw = 0, calibrado por el equipo con el scan real. El frame `laser`
  ahora mira hacia **atrás** del robot. Por eso `andesrobot_slam/config/rplidar_c1_filter.yaml`
  pasó de recortar |ángulo| > 173° a recortar |ángulo| < 7° (la columna quedó en torno a 0°).
- **Cámara de la pinza**: `rsp.launch.py` y `display.launch.py` aceptan `gripper_camera:=`.
- Se conservó lo nuestro: `lift_fijo`, la pose de arranque y el formato a 99 columnas.

## Por qué no se copió `brazo_milo/`

`ros2_ws/src/drivers/brazo_driver` y `firmware/brazo_mega` del repo ya vienen de esa misma entrega
y además tienen lo del 26-nov: firmware **v5** (servo de 270° por microsegundos, 0..297°) y sus
topes en `brazo_driver.yaml`. El zip trae la versión del 25-nov (servo 0..180°).

## Actualización del mismo día: versión viva de la Jetson

El zip resultó más viejo que lo que corre en la Jetson, así que después se copió por SSH desde
`milo@10.43.0.146:~/milo_ws` y reemplazó a lo del zip: `milo_mapeo` completo (`nav2_milo.yaml` y
`bt_milo.xml` del 26-nov, launch, `limitar_teleop`), `hoverboard_calibracion.yaml` (18-nov),
`robot.sh` (con `driver`, `detener`, `panel` y teleop con Xbox), `panel_robot.py`, `README.md` y los
mapas (9; solo `.pgm`, `.yaml` y las vistas: los grafos `.posegraph`/`.data` no se copiaron).
También se trajo el teleop de Xbox de `~/repos/Structure-Embedded-Systems_MILO/milo_arm_driver`
(brazo + garra + ruedas), fusionado en `ros2_ws/src/drivers/brazo_driver`.

Agregado aquí, que NO está en la Jetson (si el equipo manda otra versión, volver a ponerlo):

- `milo_mapeo/launch/mapeo.launch.py` y `navegacion.launch.py`: `SETA_PC`, que con la variable
  `MILO_SETA_LINEA=-1` desactiva la seta física (en un PC ese pin no existe y las ruedas quedarían
  bloqueadas). Lo mismo en `jetson/robot.sh driver`.
- Los mismos dos launches (29-nov-2026): `SIN_RSP`, que con `MILO_SIN_RSP=1` no lanza su
  `robot_state_publisher` (el del brazo plegado), para correr junto con el brazo real en el mismo
  contenedor (`./robot.sh todo`); y en `mapeo.launch.py` la webcam toma su valor por defecto de
  `MILO_CAMARA` (`todo` la apaga si está la Gemini, que también es una webcam UVC).
- `jetson/robot.sh`: las rutas (`WS`) y `build` con `--packages-up-to milo_mapeo`.
- `brazo_driver`: puerto sin HUPCL, aviso de versión del firmware y `seta_linea:=` en el launch.

## Cómo se usa

- **En la Jetson** (nativo): `cd jetson && bash instalar.sh`, luego `./robot.sh`,
  `./robot.sh navegar <mapa>`, etc. (instrucciones en `README.md` de esta carpeta; donde dice
  `ros2_ws/...` ahora es `../ros2_ws/...`). `./robot.sh build` compila solo `milo_mapeo` y lo que
  necesita (`--packages-up-to milo_mapeo`), no el brazo ni Gazebo.
- **En el PC** (Docker), con el lidar y el hoverboard enchufados al PC: `./robot.sh equipo ...` corre
  este mismo `robot.sh` dentro del contenedor (la carpeta se monta en `/jetson`), así que los
  comandos son los de la Jetson con `equipo` delante:

  | En la Jetson | En el PC |
  |---|---|
  | `./robot.sh` (mapear) | `./robot.sh equipo` o `./robot.sh mapear` |
  | `./robot.sh teleop` | `./robot.sh equipo teleop` |
  | `./robot.sh mapa casa` | `./robot.sh equipo mapa casa` |
  | `./robot.sh navegar casa` | `./robot.sh navegar casa` |
  | `./robot.sh ubicar` | `./robot.sh ubicar` |
  | `./robot.sh detener` | `./robot.sh equipo detener` |

  Desde el 1-dic-2026 `./robot.sh teleop`, `mapa`, `nav` y `rviz` **sin** `equipo` hacen lo mismo
  (el stack propio del repo para la base real se quitó; en simulación sigue). En el PC no hay seta de
  emergencia, los puertos se detectan solos (`docker/detectar_puertos.py`) y no se usa el
  `tf2_ros` parchado (la imagen trae tf2_ros 0.25.22 y el parche es de la 0.25.24).
- **Control de Xbox en el PC**: `./robot.sh xbox` (brazo + garra + ruedas).
- **Revisión**: `./robot.sh revisar` (`jetson/revisar.py`) escucha 8 s y dice si de verdad llegan
  las ruedas, el lidar, el filtro y el mapa; `./robot.sh mapear` y `navegar` la corren solas a los
  20 s. Íconos de escritorio para el PC: `docker/instalar_iconos.sh` (MILO mapear, panel y Xbox).
- **El lidar NO puede ir en un hub USB sin fuente**: el 27-nov-2026, cada vez que arrancaba su
  motor, el hub fallaba (kernel: `USB disconnect` o `urb stopped: -32` en los dos adaptadores), el
  driver del lidar quedaba abierto pero mudo y RViz se veía vacío. Enchufarlo directo al PC.
- `hoverboard_bridge` y `brazo_driver` necesitan `python3-serial`: está en la imagen desde el
  27-nov-2026 (capa final del Dockerfile).

## Pendiente / sin probar

- No se probó en Gazebo después de la fusión (el cambio del frame `laser` afecta al mapeo simulado).
- No se probó en el robot real: el día de la fusión el USB de la Jetson no detectaba dispositivos.
- `./robot.sh equipo ...` y `./robot.sh xbox` en el PC: los launch cargan y el teleop funciona con
  el Arduino simulado, pero no se manejó el robot real con ellos todavía.
- Los grafos de slam_toolbox (`mapas/*.posegraph`, `*.data`) están en `.gitignore` por tamaño.
