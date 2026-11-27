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

## Cómo se usa

- **En la Jetson** (nativo): `cd jetson && bash instalar.sh`, luego `./robot.sh`,
  `./robot.sh navegar <mapa>`, etc. (instrucciones en `README.md` de esta carpeta; donde dice
  `ros2_ws/...` ahora es `../ros2_ws/...`). `./robot.sh build` compila solo `milo_mapeo` y lo que
  necesita (`--packages-up-to milo_mapeo`), no el brazo ni Gazebo.
- **En el PC** (Docker): `./sim.sh build` o `./robot.sh build` compilan también estos paquetes
  (13 en total). Los launch de `milo_mapeo` cargan dentro del contenedor. `hoverboard_bridge`
  necesita `python3-serial`: está en el Dockerfile desde el 27-nov-2026 (capa final), así que hay
  que reconstruir la imagen una vez con `./robot.sh imagen` para tenerlo.

## Pendiente / sin probar

- No se probó en Gazebo después de la fusión (el cambio del frame `laser` afecta al mapeo simulado).
- No se probó en el robot real: el día de la fusión el USB de la Jetson no detectaba dispositivos.
- La Jetson tiene en su `~/milo_ws` archivos **más nuevos** que el zip (`nav2_milo.yaml` y
  `bt_milo.xml` del 26-nov 17:54, y más mapas). No se trajeron: revisar con el equipo cuál vale.
- Los grafos de slam_toolbox (`mapas/*.posegraph`, `*.data`) están en `.gitignore` por tamaño.
