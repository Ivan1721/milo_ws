# Brazo de Milo (`andesrobot_arm`)

Cinemática directa e inversa del brazo + lift, control en Gazebo, planificación sin choques con
MoveIt 2 y marcador interactivo en RViz. Solo el brazo: la base se supone quieta (el diff drive y
el SLAM son de los otros paquetes). El robot real todavía no tiene driver para el brazo: esto
funciona **solo en simulación**.

## Usarlo

```bash
cd ~/milo_ws
./sim.sh brazo          # Gazebo + Milo con el brazo controlado + MoveIt + cámara + mesa + RViz
```

En RViz: herramienta **Interact** (tecla `i`), arrastra la esfera naranja y suelta. MoveIt busca un
camino sin choques y el brazo va a esa pose. Si no se mueve, no hay camino: la pose está fuera de
alcance o choca con la mesa, la columna o lo que ve la cámara (el log dice `MoveIt no movió el
brazo` y por qué): clic derecho en la esfera → **Volver a la pinza**.

Mandar una pose a mano (en otra terminal, `./sim.sh shell`):

```bash
ros2 topic pub --once /arm/target_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: base_footprint}, pose: {position: {x: 0.5048, y: -0.2163, z: 1.862},
    orientation: {x: -0.1252, y: 0.5501, z: -0.7869, w: 0.2502}}}"
```

Abrir / cerrar la pinza (`right_finger_joint`: −0.007 cerrada … 0.016 abierta; `left_finger_joint` siempre
el valor opuesto: los dos dedos se mandan juntos, en espejo, y una meta con un solo dedo se rechaza):

```bash
ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [right_finger_joint, left_finger_joint], points: [{positions: [0.016, -0.016], time_from_start: {sec: 1}}]}}"
```

Sin Docker (ROS Humble instalado en el PC): `ros2 launch andesrobot_arm arm_sim.launch.py`
(`gui:=false` sin ventana de Gazebo, `rviz:=false` sin RViz, `camara:=false` sin la cámara de la
pinza, `mesa:=false` sin la mesa de prueba, `puerta:=true` la puerta de prueba en vez de la mesa,
`moveit:=false` con la cinemática inversa propia en vez de MoveIt, `octomap:=false` sin el mapa de
la cámara en la escena, `bolsa:=true` una bolsa con asas en el suelo en vez de la mesa). Con
Docker los mismos argumentos van después de `./sim.sh brazo` (por ejemplo
`./sim.sh brazo objetos:=tenedor octomap:=false`).

**Ojo con `octomap:=false` antes del 24-nov-2026:** no apagaba nada. `MoveItConfigsBuilder` carga
`config/sensors_3d.yaml` por su cuenta si nadie lo pidió, así que `move_group` seguía armando el
OctoMap con la cámara. Se vio porque la bolsa agarrada "chocaba" con el OctoMap. Ahora el launch
vacía los sensores. Las pruebas anteriores que dicen `octomap:=false` (tenedor, puerta, objetos)
corrieron en realidad CON OctoMap.

Tests (sin ROS corriendo, dentro de `./sim.sh shell`):
`source /ros2_ws/install/setup.bash && cd /ros2_ws/src/andesrobot_arm && python3 -m pytest -q test`

Prueba de humo en Gazebo, sin ventanas (~2 min, con el contenedor levantado y sin otra simulación
andando): `bash /ros2_ws/src/andesrobot_arm/scripts/prueba_gazebo.sh`. Comprueba controladores,
`/joint_states`, los 4 canales de la cámara, una pose alcanzable, y con MoveIt que la mesa está en
la escena, que una pose dentro de la mesa se rechaza y que el OctoMap se llena; después la pinza, y
apaga todo al final. `MOVEIT=false bash .../prueba_gazebo.sh` la corre con `arm_ik_node`.

**Pinza por fuerza.** Los dedos se mandan por esfuerzo, no por posición: `gripper_controller` usa
un PID (`gains` en `config/arm_controllers.yaml`) y Gazebo recorta la fuerza al tope
`gripper_force` (20 N) del URDF, así que al cerrar sobre un objeto el dedo se frena contra él y
sigue empujando, como el servo real trabado. Cada dedo tiene su PID (el izquierdo ya no es
*mimic* en la simulación: así se iba corriendo con los movimientos del brazo). Por qué 20 N, el
amortiguamiento y los parámetros de contacto: comentarios de `andesrobot.urdf.xacro` y
`andesrobot.arm_control.xacro`. Prueba (con la simulación corriendo; mejor sin mesa ni cámara:
`ros2 launch andesrobot_arm arm_sim.launch.py gui:=false rviz:=false mesa:=false camara:=false`):
`python3 /ros2_ws/src/andesrobot_arm/scripts/prueba_pinza.py` pone cajas fijas de 10 a 45 mm entre
los dedos y comprueba que la apertura queda a menos de 1 mm del ancho sin temblar (7-nov: < 0.1 mm
de error, < 0.25 mm de temblor).

**Levantar un objeto suelto** (fase 2 de P15). `scripts/prueba_levantar.py` pone una caja suelta
de 30 mm sobre un pedestal entre los dedos, cierra, sube el lift 5 cm y mide durante 10 s cuánto se
corre la caja respecto del TCP (su pose la publica el plugin `gazebo_ros_p3d` del SDF de la caja).
Dos cosas hicieron falta:
- **Brazo por velocidad.** Con mando por posición, `gazebo_ros2_control` pone cada articulación en
  la posición pedida de un salto en cada paso, sin velocidad, y el roce de los dedos no arrastra la
  caja: subió 0 mm de 50. Ahora `arm_controller` manda velocidad
  ($`v = v_\mathrm{ref} + p\,(q_\mathrm{ref} - q)`$, `ff_velocity_scale` 1, $`p`$ = 20 s⁻¹ y 60 s⁻¹
  el lift) y la caja sube con la pinza. En reposo el brazo queda a ~1e-5 rad del objetivo y el lift
  a 0.3 mm. Prueba de humo completa en verde con MoveIt y con `arm_ik_node`.
- **Apretar, no cerrar del todo.** Si los dos dedos empujan con el tope, nada los centra y la caja
  se va de lado (3.8 mm en 10 s con 1 kg). Mandando cada dedo 2 mm más adentro del ancho
  (`--apriete`), cada uno empuja $`p \cdot 2`$ mm = 20 N y si la caja se corre, un dedo empuja más
  que el otro y la devuelve. En la pinza real lo hace el piñón que mueve los dos dedos.
Resultado (7-nov, contacto de los dedos kp 1e6, kd 300): de 0.1 a 0.5 kg la caja sube con la pinza
y se corre 0.05–0.4 mm en 10 s (8 de 8); con 1 kg resbala 2–3 mm al arrancar la subida (no pasa).
`python3 /ros2_ws/src/andesrobot_arm/scripts/prueba_levantar.py --masa 0.1 0.5` (misma simulación
que `prueba_pinza.py`, con la pinza en la pose inicial).

## MoveIt 2: planificar sin choques

Desde el 18 de octubre de 2026, `./sim.sh brazo` lanza **MoveIt 2** (`move_group`) con la
configuración del paquete `andesrobot_moveit_config`, y `arm_moveit_node` reemplaza a `arm_ik_node`.
Cada pose que llega a `/arm/target_pose` se convierte en una petición a la acción `/move_action`:

1. `move_group` arma la **escena de planificación**: el robot (URDF + SRDF), la mesa de prueba
   (la publica `arm_moveit_node` como dos cajas en `/planning_scene`) y, con `octomap:=true`, lo
   que ve la cámara de la pinza como OctoMap (celdas de 2 cm; `config/sensors_3d.yaml`).
2. Resuelve la IK con KDL para el grupo `brazo` (lift + joint_1…6, de `base_footprint` a
   `gripper_tcp`) y busca con OMPL (RRT-Connect) un camino completo que no choque en ningún tramo.
3. Le pone tiempo con rampas de aceleración (TOTG, límites en `config/joint_limits.yaml`, al 50 %
   por defecto) y lo ejecuta en el mismo `arm_controller`, vigilando que llegue a tiempo.

Si no hay camino, `arm_moveit_node` lo dice en el log con el código de MoveIt explicado («no
encontró un camino: la meta está fuera de alcance, choca con algo… o no tiene solución de IK») y
el brazo no se mueve. Es la diferencia de fondo con `arm_ik_node`: una pose dentro de la mesa
ahora se **rechaza** en vez de ejecutarse.

Parámetros de `arm_moveit_node` (`--ros-args -p nombre:=valor`):

| Parámetro | Default | Uso |
|---|---|---|
| `planning_time` / `planning_attempts` | 5.0 s / 5 | tiempo e intentos de OMPL |
| `velocity_scaling` / `acceleration_scaling` | 0.5 / 0.5 | fracción de los límites de `joint_limits.yaml` |
| `tolerancia_pos` / `tolerancia_rot` | 2 mm / 0.02 rad | esfera y ángulo por eje que se aceptan como «llegó» |
| `position_only` | false | ignorar la orientación |
| `joint_6_max` | 1.5708 rad | la meta pide además \|joint_6\| ≤ este valor, para que la cámara (detrás de la muñeca) no quede de cabeza; 0 = sin esta restricción |
| `mesa` / `mesa_frame` | true / `base_footprint` | publicar la mesa de prueba como obstáculo; `mesa:=false` del launch la apaga |
| `mantener_orientacion` | false | cada meta es solo una **traslación**: se ignora la orientación pedida y la pinza va en línea recta sin girar (ver abajo); se cambia en marcha con `ros2 param set /arm_moveit_node mantener_orientacion true` |
| `respaldo_ompl` / `tolerancia_camino` / `tiempo_con_restriccion` | false / 0.1 rad / 10 s | si la línea recta no sale, probar OMPL con la orientación como restricción del camino (apagado: poco confiable, ver abajo) |

**Trasladar la pinza sin girarla** (para llevar un objeto agarrado, por ejemplo una taza con
líquido, sin volcarlo). Con `mantener_orientacion:=true`, `arm_moveit_node` toma la orientación
actual de la pinza (TF de `gripper_tcp`) y le pide a MoveIt un **camino en línea recta**
(`/compute_cartesian_path`, sin choques): en una recta la orientación no cambia nada, por
construcción. Entre dos puntos seguidos (5 mm) ninguna articulación puede girar más de 0.3 rad ni
el lift moverse más de 2 cm (`revolute_jump_threshold` / `prismatic_jump_threshold`): sin ese
límite, una recta de 222 puntos le dio media vuelta a la muñeca entre dos puntos y la pinza giró
180° aunque en cada punto tenía la orientación pedida. Si la recta choca, sale del alcance o
necesita esa media vuelta, el brazo **no se mueve** y lo avisa: hay que mandar un punto
intermedio. Medido el 13-nov (Gazebo sin ventanas, pinza hacia abajo, tres traslaciones de 29 a
69 cm repetidas): **sin** la opción, el camino libre de OMPL giró la pinza 110-180° a medio camino
en 6 de 6 movimientos (llegaba bien orientada); **con** ella, 6 de 6 llegaron en línea recta girando 2.3° como máximo. La otra
forma, OMPL con la orientación como restricción del camino (`path_constraints`,
`respaldo_ompl:=true`), falló en 4 de 6 (código -2: MoveIt revisa el camino ya interpolado y
entre dos posturas que cumplen la pinza giraba ~0.2 rad), y en una corrida sin log hubo dos
movimientos con vueltas de 180° que no se pudieron explicar; por eso está apagada.

Archivos de `andesrobot_moveit_config/config/`: `andesrobot.srdf` (grupos `brazo` y `pinza`,
posturas `cero`, `frente`, `abierta`, `cerrada`, y los pares de piezas sin revisión de choques),
`kinematics.yaml` (KDL), `joint_limits.yaml`, `moveit_controllers.yaml` (los mismos controladores de
`arm_controllers.yaml`), `ompl_planning.yaml` y `sensors_3d.yaml` (OctoMap). En RViz, los paneles
*Escena de MoveIt* (obstáculos y OctoMap en verde) y *Trayectoria planificada* muestran lo que
planifica (`rviz/arm_moveit.rviz`).

Si cambia la geometría del robot (una pieza nueva, la cámara en otro lugar), regenerar los pares
de piezas que no chocan del SRDF (dentro de `./sim.sh shell`):

```bash
X=$(ros2 pkg prefix andesrobot_description)/share/andesrobot_description/urdf/andesrobot.urdf.xacro
ros2 run moveit_setup_assistant collisions_updater --urdf $X \
  --xacro-args "lock_arm:=false arm_control:=true gripper_camera:=true arm_controllers_file:=/tmp/c.yaml" \
  --srdf /ros2_ws/src/andesrobot_moveit_config/config/andesrobot.srdf \
  --output /tmp/andesrobot_generado.srdf --default --always --trials 30000
# y copiar las líneas <disable_collisions .../> de /tmp/andesrobot_generado.srdf al final del SRDF
```

Limitaciones de esta integración: la escena de MoveIt solo conoce los frames del robot, por eso
la mesa y el OctoMap van en `base_footprint` (vale mientras la base no se mueva); los objetos de la
mesa que ve la cámara entran como obstáculos, así que una pose que los toque se rechaza (para
agarrar uno hay que quitarlo de la escena o apagar el OctoMap); y la IK es KDL, que cerca de los
límites de las articulaciones falla más que otros solvers. TRAC-IK no tiene paquete para ROS 2
Humble (no está en el índice oficial de rosdistro); el reemplazo que sí hay es pick_ik.

**Dos opciones para probar** (con los valores por defecto todo queda como siempre; **ninguna de
las dos se ha probado todavía en la simulación**):

| Argumento | Qué cambia | Cómo se ve si funciona |
| --- | --- | --- |
| `ik:=pick_ik` | el solver de cinemática inversa pasa de KDL a pick_ik (`config/kinematics_pick_ik.yaml`; el paquete `ros-humble-pick-ik` está en el Dockerfile, hay que reconstruir la imagen) | `prueba_gazebo.sh` sigue pasando y resuelve igual o más poses que con KDL, sin tardar mucho más |
| `suavizado:=ruckig` | agrega el adaptador `AddRuckigTrajectorySmoothing` después de TOTG: la trayectoria acota también el tirón (jerk) | los movimientos arrancan y frenan sin golpes; el brazo sigue llegando a la pose |

Dentro del contenedor (`./sim.sh shell`; `./sim.sh brazo` no pasa argumentos):
`ros2 launch andesrobot_arm arm_sim.launch.py ik:=pick_ik suavizado:=ruckig`.
Si `move_group` se queja de un parámetro de pick_ik, comparar `kinematics_pick_ik.yaml` con el README
de la versión instalada. La lógica que no depende de ROS está en `andesrobot_arm/moveit_opciones.py`
(con pruebas); un módulo o archivo `.yaml` nuevo necesita `./sim.sh build`.

## Puerta de prueba (desafío: abrir una puerta empujando)

`ros2 launch andesrobot_arm arm_sim.launch.py puerta:=true` pone una puerta frente a Milo en vez de
la mesa (`worlds/puerta_prueba.sdf`): hoja de 0.90 × 2.00 m en el plano x = 0.80 m que se abre
**empujando** (alejándose de Milo, hasta 80°), bisagra a la izquierda de Milo (y = +0.45) y manija
de **palanca** a la derecha (y = −0.38), a 1.0 m de altura. Hoja y manija tienen resorte: la puerta
se cierra sola y despacio, y la manija vuelve a quedar horizontal (bajarla del todo cuesta
~1.5 N·m). No tiene pestillo todavía: se puede empujar sin bajar la manija. Los ángulos reales de
la bisagra y la manija salen en `/puerta/joint_states` (para medir los experimentos). La manija
es metálica y brillante a propósito, como las reales que hacen fallar la profundidad.

Para mirarla con la cámara de la pinza (a ~0.5 m, apuntando hacia la puerta):

```bash
ros2 topic pub --once /arm/target_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: base_footprint}, pose: {position: {x: 0.28, y: -0.30, z: 1.10},
    orientation: {x: 0.0, y: 0.0, z: 1.0, w: 0.0}}}"
```

### Detectar la manija (YOLO)

La imagen trae Ultralytics (YOLOv8/11, YOLOE) con PyTorch y CUDA; los pesos se bajan solos a
`ros2_ws/modelos/` (no va a git). Prueba del 19-10-2026 sobre la cámara simulada: YOLOE (texto
«door handle») y YOLOv8s entrenado en Open Images (que trae la clase `Door handle`) **ubican y
recortan bien la manija, pero no la reconocen** (clase equivocada, confianza < 0.06): la puerta
simulada, de colores planos, es muy distinta de las fotos con que se entrenaron. Hay que afinar
un modelo propio.

Para eso, `scripts/generar_dataset_manija.py` genera imágenes **ya etiquetadas**: con la
simulación de la puerta corriendo, mueve la pinza (MoveIt) a vistas al azar alrededor de la
manija (0.35–0.8 m, ±40° a los lados, −15° a +45° en altura), toma la foto a color y proyecta la
geometría conocida de la manija (TF + `/puerta/joint_states`) para escribir la caja, el polígono
(máscara) y 3 keypoints (`eje` de la roseta, punto de `agarre` a 7 cm, `punta` de la palanca) en
formato YOLO, en `ros2_ws/datasets/manija_sim/` (no va a git).

Si todas las fotos muestran la misma puerta café con la misma luz, el modelo aprende *esa*
puerta y no reconoce otra. Por eso, con `--variar K`, cada K fotos el generador borra la puerta de
Gazebo y pone una **variante al azar** («domain randomization»): colores y texturas de hoja,
marco y muros (madera, ladrillo, pintura); manija plateada, dorada, negra, blanca...; largo de la
palanca (10–14 cm), grosor y roseta; una luz extra de color e intensidad al azar; y la hoja
entreabierta o la manija bajada (se corre el punto de reposo de sus resortes). Las etiquetas
usan las medidas de cada variante; `meta.csv` anota cuál tiene cada foto.

Para entrenar se generan dos carpetas con distinta semilla (así la validación son puertas que el
modelo nunca vio) y luego `scripts/entrenar_manija.py` afina el modelo (pesos y gráficos en
`ros2_ws/modelos/entrenamientos/`, no van a git):

```bash
ros2 launch andesrobot_arm arm_sim.launch.py puerta:=true octomap:=false        # terminal 1
cd /ros2_ws/src/andesrobot_arm/scripts                                           # terminal 2
python3 generar_dataset_manija.py --n 300 --variar 5 --semilla 1 --salida /ros2_ws/datasets/manija_sim/train
python3 generar_dataset_manija.py --n 60 --variar 5 --semilla 2 --salida /ros2_ws/datasets/manija_sim/val
# (apagar la simulación para dejar la GPU libre)
python3 entrenar_manija.py --tarea pose     # caja + keypoints; o --tarea seg (máscara)
```

«Afinar» (fine-tuning) es partir de un modelo ya entrenado con miles de fotos (COCO) y enseñarle
solo la clase nueva: necesita cientos de imágenes y minutos, no millones y días.

Medido: de 9 a 11 s por foto; una vista que MoveIt no alcanza se salta.

Probar el modelo con lo que ve la cámara (con la puerta en la simulación y la pinza apuntando a
la manija; en otra terminal, `./sim.sh shell`):

```bash
ros2 run andesrobot_arm capturar_camara --ros-args -p carpeta:=/ros2_ws/capturas/prueba && \
yolo pose predict model=/ros2_ws/modelos/entrenamientos/manija_pose/weights/best.pt \
  source=/ros2_ws/capturas/prueba/color.png project=/ros2_ws/capturas name=yolo exist_ok=True
# -> ~/milo_ws/ros2_ws/capturas/yolo/color.jpg con la caja y los 3 keypoints
```

Si `capturar_camara` dice «No llegó nada por /gripper_camera/...», no hay simulación corriendo.
Para detectar **en vivo** y obtener la manija en 3D está `manija_node` (**sin probar todavía en la
simulación**; la geometría que usa, `andesrobot_arm/manija.py`, sí tiene pruebas con una puerta
sintética):

```bash
ros2 run andesrobot_arm manija_node --ros-args -p use_sim_time:=true      # dentro del contenedor
# opciones: -p confianza:=0.5  -p distancia_previa:=0.30  -p enviar_previa:=true
#           -p acercar:=true  -p distancia_final:=0.05  -p tiempo_max:=30.0
```

Cada 0.5 s corre el modelo sobre la imagen a color y pasa los keypoints `eje`, `agarre` y `punta` a
puntos 3D: cada píxel a color es un rayo que se sigue hasta tocar la superficie de la imagen de
profundidad (cámaras con otra resolución y otro campo de visión). Si la profundidad falla sobre la
manija brillante, se usa el plano de la puerta ajustado con los píxeles de alrededor, corrido 5 cm
hacia el robot (lo que sobresale la manija). Lo mismo si el rayo pasó al lado de la palanca (es
delgada) y midió la hoja de detrás: un keypoint que cae sobre el plano de la puerta se cambia por
el cruce de su rayo con el plano de la manija (`corregir_saliente`). Una detección sin sentido (palanca que no mide 8–18 cm,
fuera del plano de la puerta) se descarta con un aviso. Publica en `base_footprint`:

| Topic | Qué es |
| --- | --- |
| `/arm/manija/agarre` | el punto donde se empuja la palanca |
| `/arm/manija/pose_previa` | dónde poner la pinza, a 0.30 m de la manija y mirando a la puerta (desde ahí la profundidad mide) |
| `/arm/manija/marcadores` | eje, agarre, punta y la normal de la puerta, para verlos en RViz |
| `/arm/manija/distancia` | distancia en línea recta del efector final (`gripper_tcp`) al punto de agarre [m] |
| `/arm/manija/agarre_tcp` | el punto de agarre visto desde `gripper_tcp` (x negativo = lo que falta avanzar) |

En cada detección escribe en el log cuánto le falta a la pinza (`manija.distancia_desde_tcp`):
*«manija a 0.300 m del TCP: avanzar 0.300 m, lateral −0.000 m, vertical +0.000 m»*. «Avanzar» es a
lo largo de la dirección en que apunta la pinza (su −X local); lateral y vertical, a lo largo de
sus ejes Y y Z. Con lateral y vertical cerca de 0 basta avanzar en línea recta.

**Llevar la pinza a la manija** (`acercar:=true`, clase `Acercamiento` de `manija.py`). La
profundidad no mide a menos de 0.25 m, así que el acercamiento va en dos tramos:

1. Con 3 detecciones seguidas que no se separan más de 2 cm (una suelta puede estar mal), manda
   a `/arm/target_pose` la pose previa: 30 cm antes del punto de agarre, mirando a la puerta.
2. Cuando el TCP llega (a menos de 1 cm), vuelve a detectar la manija desde ahí (más cerca y de
   frente, mejor estimación) y manda el último tramo: `distancia_final` (5 cm) antes del punto de
   agarre, a ciegas. Al llegar escribe a qué distancia quedó la pinza.

Si el brazo no llega en `tiempo_max` s (MoveIt no encontró camino), vuelve a detectar y lo
intenta de nuevo. Conviene lanzar la puerta con `octomap:=false`: con el OctoMap, la puerta y la
manija que ve la cámara son obstáculos y MoveIt rechaza una pose a 5 cm de ellas. Todavía no toca
ni baja la palanca: el arco (`arco_palanca`) ya está calculado en `manija.py`; falta ejecutarlo.

```bash
ros2 launch andesrobot_arm arm_sim.launch.py puerta:=true octomap:=false     # terminal 1
ros2 run andesrobot_arm manija_node --ros-args -p use_sim_time:=true -p acercar:=true
```

Para que la cámara vea la manija antes de lanzar el nodo, mandar primero la pinza a una pose de
partida frente a ella (x 0.387, y −0.319, z 1.086 en `base_footprint`, pinza horizontal girada
180° en Z: la cámara queda a 55 cm de la manija). El comando, de dónde sale la pose y las
alternativas a 45 y 65 cm están en [`docs/prueba_desde_cero.md`](../../../../docs/prueba_desde_cero.md#9-pinza-frente-a-la-manija-y-acercamiento),
el orden de pruebas desde un PC vacío.

`scripts/probar_manija_sin_gazebo.py` prueba el nodo de punta a punta **sin Gazebo ni YOLO** (un
brazo ideal que sigue `/arm/target_pose` por TF, una puerta plana en la profundidad y los keypoints
verdaderos con 1 px de ruido): medido el 5-nov-2026, la pinza queda a 0.050 m del punto de agarre
y la manija estimada a 0.3 mm de la verdadera. Esa prueba encontró que el rayo de un keypoint puede
pasar al lado de la palanca y llevar la pinza 5 cm de más (hasta tocar la manija): por eso
`corregir_saliente`. No reemplaza la prueba en Gazebo (MoveIt, la imagen y el modelo reales). Un
nodo o script nuevo necesita `./sim.sh build`.

**Probado en Gazebo (7-nov-2026)**, con la cámara detrás de la muñeca y desde la pose de partida:
detecta la manija estable, va a la pose previa, la detecta de nuevo a 0.300 m y termina con
«Listo: … 0.050 m». Medida con TF, la pinza quedó a 0.063 m del punto de agarre verdadero
(x 0.745): el punto detectado estaba 1.3 cm más cerca. Los marcadores en RViz no se revisaron
(prueba sin ventanas). El modelo se entrenó con fotos de la cámara anterior (sobre la pinza, sin
el cuerpo de la pinza en la imagen) y aun así la detecta.

**Primer resultado (19-10-2026)**, `yolov8s-pose` con 267 fotos de entrenamiento y 60 de
validación (puertas que no vio), 100 épocas en 6 minutos (RTX 3070): encuentra la manija en las
60 (mAP50 0.995), los keypoints caen a ~2–3 px del punto verdadero (peor: 9.5 px en una imagen
de 640×480) y tarda 12 ms por imagen. Ojo: eso mide *simulación contra simulación*; con una
puerta real todavía no está probado (siguiente paso: fotos de una puerta real).

**La base resbala.** En la simulación, cada movimiento del brazo
hace retroceder la base ~1 mm, **aunque no toque nada** (medido moviendo el brazo en el aire: 1.4
cm en 12 movimientos). En una corrida de 300 fotos la base terminó 0.41 m atrás y girada 24°, y
MoveIt fallaba 1 de cada 3 vistas porque la puerta quedaba lejos. Las etiquetas siguen bien (se
calculan con la TF del momento), pero se pierde tiempo. Por eso el generador baja la aceleración
del brazo (`--aceleracion 0.2`), no intenta vistas que dejen el TCP a menos de 12 cm de la hoja
(`--margen`), avisa cuando la base se movió 5 cm y **para a los 15 cm** (`--deriva_max`): se
relanza la simulación y se sigue con `--inicio N` (lo dice el mensaje). Esto también importa para
empujar la puerta de verdad: la fuerza del brazo puede mover la base.

## Objetos sobre la mesa (modelo de objetos del reglamento)

Igual que con la manija, pero con objetos: un modelo YOLO **de detección** entrenado con el
dataset del reglamento (`dataset_reglamento2`, YOLO11n, 27 clases: bag, book, bottle, bowl, box,
card, cereal_box, cleaning_supply, clothing, colgate_box, cup, drink, electronic_device, food,
fork, fruit, key, knife, pitcher, plate, pringles, redbull_can, rubik_cube, spoon, tool, tray,
writing_tool) encuentra el objeto y `objeto_node` lleva la pinza frente a él. Los pesos van en
`ros2_ws/modelos/objetos/best.pt` (no van a git: se copian a mano).

**Escenario** (`objetos:=...`, basado en `sim_cup_bowl`): la misma mesa de siempre (así MoveIt
ya la conoce como obstáculo) con objetos escaneados de objetos reales. El catálogo
`config/objetos.yaml` tiene 40, de 24 clases (sin modelo: colgate_box, key y drink): 30
escaneados de Google Scanned Objects (Gazebo Fuel) y del set YCB, todos CC-BY 4.0, y 10 del equipo
de visión (ver más abajo). Cuatro de los de Fuel (`bowl_amarillo`, `taza_azul`, `consola`,
`plato_ensalada`) se agregaron el 15-nov porque los usa la prueba de detección del equipo
(`prueba_completa.zip`); todavía no se han puesto en la simulación ni evaluado. Cinco del equipo
(`cubiertos_equipo`, `cuchara_equipo`, `rubik_equipo`, `botella_equipo`, `bolsa_tela`) son de su
mundo de prueba del modelo de 9 clases (`entorno_objetos.zip`, 15-nov, `entrega: entorno_objetos`
en el catálogo): sin licencia, salen de `ros2_ws/modelos/entorno_objetos.zip` copiado a mano.
`bolsa_papel` es la misma bolsa de tela en café papel (como la bolsa de supermercado): misma
malla, otra carpeta (`carpeta: bolsa_3d_papel`) y otro color (`color:`, que `descargar_objetos.py`
aplica al material con `tenir_mtl`). Probada sola el 16-nov: ninguno de los dos modelos la
detecta (el de 9 clases vuelve a poner su `bag` sobre la pinza; el de 27 la ve como `clothing`). `objetos:=true` pone la
taza y el bowl originales; `objetos:=taza,platano,pringles` los que se pidan (ids o clases, hasta
10: una fila de 5 en x = 0.80, al alcance del brazo, y otra en x = 0.95). Los modelos se bajan
una vez a `ros2_ws/modelos/gazebo/` (no va a git, ~450 MB); el launch suma esa carpeta a
`GAZEBO_MODEL_PATH` y pone los objetos recién cuando los controladores del brazo están andando:

```bash
python3 /ros2_ws/src/andesrobot_arm/scripts/descargar_objetos.py               # una vez (internet)
python3 /ros2_ws/src/andesrobot_arm/scripts/descargar_objetos.py --lista       # ids y clases
ros2 launch andesrobot_arm arm_sim.launch.py objetos:=true octomap:=false      # terminal 1
# Pinza frente a la mesa, cámara a 50 cm del centro de la mesa mirando 40° hacia abajo:
ros2 topic pub --once /arm/target_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: base_footprint}, pose: {position: {x: 0.531, y: -0.009, z: 0.941}, orientation: {x: -0.1736, y: 0.0, z: -0.9848, w: 0.0}}}"
ros2 run andesrobot_arm objeto_node --ros-args -p use_sim_time:=true -p clase:=cup -p acercar:=true
# opciones: -p clase:=''  (la detección más segura, de cualquier clase)  -p confianza:=0.4
#           -p distancia_previa:=0.30  -p distancia_final:=0.10  -p inclinacion:=20.0
```

Cómo pasa de la caja a un punto 3D (`andesrobot_arm/objetos.py`, 8 pruebas en
`test/test_objetos.py`): el modelo solo da un rectángulo, así que se toman 25 píxeles de su parte
central, cada uno es un rayo que se sigue hasta la profundidad (la misma `punto_en_rayo` de la
manija) y el punto del objeto es la **mediana** (no se mueve si unos pocos rayos tocan la mesa).
Es un punto de la cara que mira a la cámara, no el centro del objeto. La pinza llega desde el lado
de Milo, inclinada `inclinacion` grados hacia abajo, en los mismos dos tramos que la manija
(`manija.Acercamiento`): 30 cm, detectar de nuevo y `distancia_final`. Publica `/arm/objeto/punto`,
`/arm/objeto/pose_previa`, `/arm/objeto/marcadores`, `/arm/objeto/distancia` y `/arm/objeto/punto_tcp`.

**Probado en Gazebo (6-nov-2026), clase `cup`:** desde la pose de arriba, detecta la taza (0.75),
va a la pose previa (quedó a 0.300 m), la detecta de nuevo (0.66, el punto se movió 1 cm) y
termina con la pinza a 0.103 m del punto detectado (pedido 0.10 m), justo frente a la taza. Esa
prueba se hizo antes de corregir el orden de los colores (ver abajo). **Repetida el 7-nov-2026**,
con los colores corregidos y la cámara detrás de la muñeca: detecta la taza blanca (0.83) en
(0.79, −0.26, 0.79), llega a la pose previa (0.301 m) y termina a 0.100 m. Desde atrás la pinza
ocupa el tercio de abajo de la imagen y el modelo a veces la llama `card` (0.22); `objeto_node` no
se confunde porque busca la clase pedida.

Qué hace `descargar_objetos.py` con cada modelo, y por qué (cada cosa salió de una prueba):
- **Material:** sin arreglo los objetos se veían negros (sin color ambiente `Ka`, o `Ka` en 0) o
  grises sin textura (la textura en otra carpeta, o la malla sin `usemtl`, como el tarro de
  Pringles). Copia la textura junto a la malla, pone `Ka` blanco y agrega el `usemtl`.
- **Masa e inercia:** los de Google traen 1 kg por defecto; se pone la del catálogo, con la inercia
  de una caja del tamaño de la malla.
- **Colisión = caja que encierra la malla:** con la malla como colisión y la masa real, la taza se
  caía de lado sola. Se ve igual (lo visual sigue siendo la malla); para agarrar de verdad habría
  que revisarlo.
- **Medidas** en `milo.json`: el launch las usa para dejar la base del objeto sobre la mesa (los de
  YCB no tienen el origen en la base).
- Descartados al probarlos: la botella de agua de Fuel (formato `.glb`, que Gazebo clásico no lee:
  va la de mostaza de YCB) y la lata de Coca-Cola de Fuel (su malla deja la lata 28 cm bajo su
  origen y salía disparada de la mesa: `drink` quedó sin modelo).

**Colores invertidos (corregido el 7-nov):** `image_to_array` da la imagen en RGB y Ultralytics
supone que un arreglo viene en BGR, como OpenCV: `objeto_node`, `manija_node` y
`evaluar_objetos.py` le pasaban al modelo los colores cambiados (rojo ↔ azul; la mesa café se
veía azul). Ahora dan vuelta los canales. No pasaba al probar con fotos guardadas (`yolo predict
... color.png`), porque Ultralytics lee bien los archivos. `manija_node` no se volvió a probar
en Gazebo después del arreglo.

**¿Qué clases reconoce el modelo en la simulación?** `scripts/evaluar_objetos.py` pone cada objeto
solo en (0.80, 0), mira desde tres vistas (de frente a 30° y 40°, y desde arriba), corre el modelo
con confianza mínima 0.1 y escribe un CSV en `ros2_ws/resultados/objetos/` y las fotos en
`ros2_ws/capturas/evaluacion_<fecha>/` (~40 s por objeto):

```bash
ros2 launch andesrobot_arm arm_sim.launch.py objetos:=true octomap:=false      # terminal 1
python3 /ros2_ws/src/andesrobot_arm/scripts/evaluar_objetos.py                  # todos (~17 min)
python3 /ros2_ws/src/andesrobot_arm/scripts/evaluar_objetos.py taza platano     # algunos
```

Resultado del 7-nov-2026 (con los colores ya corregidos): **4 de 26** reconocidos en al menos una
vista. Confianza de la clase correcta (frente 30° / frente 40° / arriba; «–» = no la encontró):

| Reconocidos | Confianza | Lo que ve en los demás |
|---|---|---|
| taza (ACE, cup) | 0.86 / 0.74 / 0.82 | mochila → clothing (0.40–0.81); sopa → drink (0.74) |
| taza blanca (cup) | 0.24 / 0.43 / 0.73 | bowl blanco → cup desde arriba (0.58) |
| tenedor (fork) | 0.20 / 0.65 / – | la mesa vista desde arriba → card (0.4–0.9) en casi todas las fotos |
| juego de cartas (card) | 0.13 / – / – | los otros 19 (bowl turquesa, botella, plátano, Rubik, Pringles…): nada, o card |

Las fotos se ven bien (objetos parados, con su textura y su tamaño real), así que el límite es del
modelo con imágenes de simulación: está entrenado con fotos reales (`dataset_reglamento2`) y a 50
cm muchos objetos se ven chicos. Detectar la mesa como `card` es un falso positivo que
`objeto_node` evita solo porque busca una clase pedida. Para usarlo en la simulación habría que
sumar fotos de estos objetos simulados al entrenamiento, como se hizo con la manija (P14 en
`docs/PENDIENTES.md`).

**Con varios objetos a la vez: `scripts/evaluar_grupos.py`** (15-nov-2026). Es la prueba del equipo de visión (`prueba_completa.zip`: 5 grupos por tema,
una foto por grupo), pero con Milo y la cámara de la pinza. Los grupos (`GRUPOS` en
`andesrobot_arm/grupos.py`) son los suyos armados con nuestro catálogo: los mismos modelos de
Google cuando los hay, y donde ellos usan modelos de Sketchfab que no vinieron en el zip, el
nuestro de esa clase:

| Grupo | Objetos (id del catálogo) |
|---|---|
| cocina | taza_blanca, bowl_turquesa, plato, bandeja, jarro |
| cubiertos (y comida) | tenedor, cuchara, cuchillo, platano, sopa, cereal |
| bebidas (y aseo) | redbull, pringles_equipo, botella, cloro (drink no tiene modelo) |
| pequenos (objetos pequeños) | tarjeta_equipo, rubik, plumon (key y colgate_box no tienen modelo) |
| varios | consola, martillo, libro, sombrero, bolsa_tela (hasta el 15-nov a las 23 h, bolsa_equipo, la negra) |

Por cada grupo: pone los objetos en dos filas sin que se toquen (`grupos.acomodar` prueba todos
los repartos, con cada objeto derecho o girado 90°, y elige el que deja las filas parejas y los
de cara más chica hacia la cámara adelante, para que no tapen a los de atrás; los altos y
delgados, como la lata, van siempre atrás, porque adelante la lata se cayó), lleva la pinza a
las 3 vistas de `evaluar_objetos.py` (con la mesa llena, `frente40` y `arriba` ya muestran los
dos extremos; `arriba` corrida 20 cm a los lados se probó y salía girada en diagonal), corre el
modelo y, como
sabe dónde puso cada objeto, proyecta su centro en la foto (TF `odom` → cámara y `camera_info`)
para ver qué caja de YOLO lo contiene. Así separa «lo encontró», «lo confundió con otra clase»
y «no salía en la foto», cosa que la prueba del equipo no puede (ella solo mira si la clase
apareció en algún lugar de la foto). Escribe un CSV en `ros2_ws/resultados/objetos/` y las fotos
con un punto en cada objeto (verde = encontrado) en `ros2_ws/capturas/grupos_<fecha>/`:

```bash
ros2 launch andesrobot_arm arm_sim.launch.py objetos:=true octomap:=false      # terminal 1
python3 /ros2_ws/src/andesrobot_arm/scripts/evaluar_grupos.py                   # los 5 grupos
python3 /ros2_ws/src/andesrobot_arm/scripts/evaluar_grupos.py cocina varios     # algunos
python3 /ros2_ws/src/andesrobot_arm/scripts/evaluar_grupos.py \
  --modelo /ros2_ws/modelos/entrega1_2026-11-15/best.pt                          # otro modelo
```

Las clases que el modelo no tiene (el de 9 clases del 15-nov no tiene `cup`, por ejemplo) se
marcan aparte y no cuentan en el total. Una caja de YOLO que contiene el centro de más de un
objeto no se cuenta para ninguno (el modelo a veces ve media mesa como `clothing` o `card`).

Resultado del 15-nov-2026 (simulación sin ventanas, confianza ≥ 0.25):

| Modelo | 5 grupos por tema | Grupo `equipo` (sus 9 objetos) |
|---|---|---|
| 27 clases (`modelos/objetos/best.pt`, 9-nov) | **10 de 23**: taza, bowl, plato (0.86–0.93), jarra 0.69, cereal 0.87, Red Bull 0.73, martillo 0.79, bolsa (caja) 0.61, cuchara 0.28 | **5 de 9**: bowl 0.93, tenedor 0.71, Red Bull 0.47, tarjeta 0.29, Rubik 0.28 |
| 9 clases (`entrega1_2026-11-15/best.pt`) | **3 de 9** (14 de sus clases no las tiene): Red Bull 0.90, bowl 0.81, tenedor de YCB 0.57 | **4 de 9**: bowl 0.98, tenedor 0.96, Red Bull 0.92, Rubik 0.27 |

El grupo `equipo` es el mundo de prueba del modelo de 9 clases (`entorno_objetos.zip`): un objeto
por clase, los mismos modelos con que parece entrenado. Ni ahí ninguno de los dos modelos
encuentra las Pringles (las ven como `redbull`), la cuchara (viene parada, 17 cm), la botella ni
la bolsa de tela; la bolsa (49 cm de alto, en la fila de atrás) sale cortada por arriba en las
tres vistas, que apuntan a (0.80, 0). **Sola y centrada** (`evaluar_objetos.py bolsa_tela
bolsa_equipo`; ojo, ese script anota la mejor caja de la clase en TODA la foto, esté donde esté):
el de 27 clases pone una caja `bag` justo sobre la bolsa del equipo (la caja negra, 0.86 / 0.85)
y a la de tela la ve como `clothing` (0.58 desde arriba). El de 9 clases **no detecta la bolsa de
tela de forma confiable**: de frente su mejor `bag` (0.38) está sobre la pinza, y la otra (0.64)
cubre casi toda la foto (la bolsa, a 0.80 m, llena la imagen); desde arriba, con la bolsa entera
y el asa a la vista, no da nada. Fotos en `ros2_ws/capturas/evaluacion_20261115_2337/` (9 clases)
y `_2338/` (27 clases).

Cada caja de YOLO se le asigna al objeto con el que más se superpone (IoU ≥ 0.25 con el
rectángulo de su caja 3D proyectada en la foto). La primera versión miraba qué caja contenía el
centro del objeto, y con la bolsa (grande, con el Rubik delante) no servía.

Lo que confunde: la bandeja como `plate` (siempre), el sombrero como `bowl`, las Pringles y la
botella como `redbull_can` o `drink`; la pinza misma sale como `plate` en casi todas las fotos
(no cuenta porque no está sobre ningún objeto). Los objetos chicos de la fila de atrás (tarjeta,
Rubik, plumón) quedan a ~70 cm de la cámara y ninguno de los dos modelos los ve. Con el modelo
de 27 clases, objeto por objeto (`evaluar_objetos.py`, 9-nov) eran 9 de 26: en grupo encuentra
más o menos lo mismo, ahora también la jarra, el cereal, la Red Bull y la bolsa. Fotos en
`ros2_ws/capturas/grupos_20261115_2333/` (27 clases) y `grupos_20261115_2329/` (9 clases).

**Modelo nuevo del equipo (9-nov-2026).** Mismas 27 clases, entrenado con `dataset_reglamento3`; el anterior quedó en `ros2_ws/modelos/objetos/anterior_2026-11-06/`. Con la base ya frenada (ver abajo), en la misma simulación: **9 de 26** con el nuevo y 3 de 26 con el anterior.

| Objeto | Nuevo (frente 30° / 40° / arriba) | Anterior |
|---|---|---|
| bowl blanco / bowl turquesa | 0.91 / 0.88 / 0.77 · 0.94 / 0.91 / 0.82 | – / – |
| taza blanca / taza | 0.79 / 0.44 / – · 0.85 / 0.87 / 0.14 | 0.53 / 0.63 |
| Rubik / martillo / manzana | 0.69 / 0.40 / – · 0.63 / 0.58 / – · 0.33 / 0.47 / – | – |
| plato / cuchara | 0.13 / 0.40 / 0.15 · – / – / 0.12 | – |
| juego de cartas | – | – / – / 0.30 |

El nuevo ya no ve la mesa como `card`, pero ve la pinza y la bandeja como `plate` y las Pringles como `drink`. En esta evaluación el tenedor no sale con ninguno (en `frente40` queda detrás de la pinza), pero desde las vistas de `agarre_node` el modelo nuevo sí lo ve (0.5–0.8): lo agarró en 2 de 4 corridas de `scripts/prueba_objetos.sh` (resultados en `docs/prueba_desde_cero.md`, paso 10). El equipo probó el modelo con una RealSense real: 17 de 21 objetos (fallan plato llano, portaminas, botella de jabón y espátula).

**Modelos 3D del equipo (9-nov-2026).** El equipo mandó, junto con el modelo, `entrega_simulacion.zip`:
su escena de prueba (cámara fija, sin Milo) con 6 objetos. Cuatro son nuevos para nosotros y quedaron
en el catálogo con `fuente: equipo`: `redbull` (la clase `redbull_can` no tenía modelo),
`pringles_equipo`, `tarjeta_equipo` y `bolsa_equipo`. Red Bull y Pringles son de Sketchfab con
licencia CC-BY (autores martin_dalm y sirerdees; página original en el catálogo): esos dos se
publican, ya convertidos por el equipo, en el release `modelos-equipo-v1` de milo_ws, y
`descargar_objetos.py` los baja de ahí (comprueba el sha256 del zip). La tarjeta y la bolsa salen
de fotos del dataset del equipo, sin licencia anotada: no se publican, y para ellas hay que copiar
a mano `entrega_simulacion.zip` a `ros2_ws/modelos/`. Las tres clases que faltaban tienen modelo en
Sketchfab según el equipo (llaves: CC-BY; lata de bebida: CC-BY-NC; Colgate: CC-BY-NC-ND, que no
permite repartir una versión convertida), pero no están convertidos para Gazebo. Desde el
9-nov van **antes** que los nuestros de su clase: pedir la clase (`objetos:=pringles`, `card`,
`bag`) elige el del equipo, y los nuestros siguen disponibles por id (`pringles_ycb`, `juego_cartas`,
`mochila`; el tarro de YCB se llamaba `pringles`, pero un id le gana a la clase).

Con la cámara de la pinza, el modelo nuevo reconoce los cuatro del equipo y ninguno de los nuestros
de esas clases:

| Clase | Nuestro | Del equipo |
|---|---|---|
| redbull_can | — (no había) | lata real de 45 × 134 mm: **0.85 / 0.89** |
| pringles | tarro oscuro de YCB: no (lo ve como `drink` 0.41) | tarro rojo con una papa al lado: **0.59 / 0.70** |
| card | caja del juego Mad Gab (no es una tarjeta): no | tarjeta de 85 × 54 mm parada, foto como textura: **0.87 / 0.88** |
| bag | mochila azul: no (la ve como `clothing` 0.88) | bolsa negra (caja de 20 × 26 × 35 cm con foto): **0.80 / 0.81** |

(frente 30° / frente 40°; desde arriba no los ve). Comparación en
[`docs/informe/img/fig_objetos_equipo.jpg`](../../../../docs/informe/img/fig_objetos_equipo.jpg).
Ojo al leerla: su `crear_estudio.py` arma escenas con estos modelos «para tomar capturas», así que
es probable que el modelo se haya entrenado con fotos de ellos; reconocerlos no prueba que
generalice. La tarjeta y la bolsa son cajas fijas (`static`): sirven para ver, no para agarrar. La
lata mide 45.5 mm y `agarre_node` descarta lo que pase de 45 mm (`ancho_max`).

**Freno de las ruedas en `arm_sim`.** Con el modelo rev. 1 la base avanzaba ~3 cm por objeto evaluado (58.5 mm en 30 movimientos medido con `scripts/deriva_base/`; con 100 N·m de freno, 0.1 mm), hasta chocar con la mesa. `arm_sim.launch.py` sube `max_wheel_torque` del plugin diff_drive de 5 a 100 N·m solo en esta simulación.

### Agarrar un objeto por su nombre (`agarre_node`)

```bash
ros2 launch andesrobot_arm arm_sim.launch.py objetos:=tenedor octomap:=false     # terminal 1
ros2 run andesrobot_arm agarre_node tenedor                                       # terminal 2
```

El nombre es un id o una clase del catálogo (`tenedor`, `fork`, `taza`, `cup`...). Son dos nodos:
`objeto_node` **ve** (YOLO + profundidad) y `agarre_node` **mueve** el brazo con lo que la visión
publica. Si `objeto_node` no está corriendo, `agarre_node` lo arranca buscando la clase del
objeto (con confianza mínima 0.2) y lo apaga al terminar. Hace una vez la secuencia completa:

0. **Recoger** (solo si la pinza quedó baja, por ejemplo de una corrida que falló): sube 10 cm en
   línea recta y va a la pose de retraer. MoveIt no sabe dónde están los objetos de la mesa (sin
   OctoMap): yendo a la vista desde cerca de la mesa, el brazo llegó a lanzar el tenedor al aire.

1. **Mirar**: abre la pinza y la lleva a una vista frente a la mesa (parámetro `vistas`, de a 6
   números: dónde va el TCP y a qué punto apunta). La cámara va sobre la pinza y mira por encima
   de ella: si la pinza apunta justo al objeto, lo tapa. Por eso las vistas apuntan 6 cm antes del
   objeto. Si no lo encuentra en 20 s, prueba la vista siguiente.
2. **Encontrar**: `objeto_node` lanza una grilla de 15 × 15 rayos por toda la caja de YOLO hasta
   la profundidad, y `agarre.analizar_objeto` separa la mesa (la altura donde más puntos se
   juntan) del objeto (lo que queda más de 4 mm arriba). Del objeto saca el eje largo (PCA), el
   largo y el ancho (lo que ocupa a lo largo del eje y cruzado a él) y el alto. Publica
   `/arm/objeto/pose` (centro y giro del eje largo) y `/arm/objeto/medidas` (largo, ancho, alto).
   `agarre_node` espera 3 mediciones seguidas que coincidan (a menos de 1 cm). Si el objeto mide
   más de 45 mm de ancho, avisa «no cabe en la pinza» y termina.
3. **Previa**: la pinza va 10 cm sobre el objeto, apuntando hacia abajo y con los dedos cruzados al
   eje largo (MoveIt, camino libre).
4. **Bajar** en línea recta (camino cartesiano de MoveIt, al 10 % de velocidad) hasta dejar las
   puntas de los dedos 5 mm sobre la mesa: las puntas sobresalen **20.4 mm** más allá del TCP
   (medido en las mallas de colisión), así que el TCP queda 25 mm sobre la mesa.
5. **Cerrar** cada dedo 2 mm más adentro que el ancho medido (como en `prueba_levantar.py`) y
   comprobar que se frenaron antes de llegar: si cerraron hasta lo pedido, no había objeto; si
   siguen abiertos del todo (49 mm), la pinza no cerró (antes eso se contaba como agarre).
6. **Unir** el objeto a la pinza en la escena de MoveIt (una caja con sus medidas pegada a
   `gripper_tcp`, que pueden tocar los dedos y `link_6_1`).
7. **Levantar** 10 cm en línea recta y **retraer** a `retraer` (TCP en (0.45, 0, 1.0), hacia
   abajo), también en línea recta para que la pinza no gire con el objeto en la mano (desde el
   13-nov; `-p mantener_orientacion:=false` vuelve al camino libre de MoveIt), y revisar que los
   dedos sigan frenados por el objeto.

Probado el 7-nov sin ventanas: con el **tenedor** en (0.80, 0), 3 de 3 corridas completas (una
partiendo con la pinza baja junto a la mesa). La
visión lo ubica a 1 cm de su centro real (168 × 21 mm medidos; la caja de colisión mide 198 × 27),
los dedos se frenan a 27.1 mm, sube 10 cm y al final queda en la mano, casi horizontal (≤ 8°). Con
la **taza** lo encuentra (78 × 81 mm) y avisa que no cabe. Hallazgos en el camino:
- Desde la vista inicial (`frente40` de `evaluar_objetos.py`, que apunta al objeto) la pinza tapaba
  el tenedor. Probando 12 vistas que apuntan antes del objeto, el modelo lo ve con 0.2–0.6.
- La altura de la mesa por percentil caía en el canto de la mesa (el tenedor está en el borde): el
  tablero contaba como objeto (64 mm de ancho). Se usa la altura más poblada.
- El centro por mediana de los puntos se corría 2.3 cm hacia la cámara (ahí hay más puntos), y el
  tenedor, agarrado fuera de centro, colgaba inclinado 29°. Se usa el punto medio de su extensión.
- `kinematics.matrix_to_quaternion` sacaba mal los signos en giros de 180° (la pinza hacia adelante
  y abajo quedaba apuntando al cielo). Corregida con el método de Shepperd; afectaba también las
  poses inclinadas de `manija_node` y `objeto_node`.
- Con el brazo por velocidad, `stopped_velocity_tolerance` = 0.01 hacía abortar toda trayectoria
  aunque el brazo llegara (en reposo la velocidad medida tiembla hasta 0.05 rad/s): ahora 0.1
  rad/s (`config/arm_controllers.yaml`). La prueba de humo no lo notó porque solo medía el TCP por
  TF; ahora exige además «Objetivo alcanzado» en el log.
- La base todavía resbala: tras ~30 movimientos del brazo quedó 1 cm adelante y girada 0.8°. No
  afecta al agarre (visión y MoveIt trabajan en `base_footprint`), pero sí a una «verdad» de Gazebo
  que suponga a Milo en el origen.

Límites: solo agarra desde arriba objetos de hasta 45 mm de ancho; el objeto que más reconoce el
modelo en la simulación y cabe es el tenedor (la cuchara y el cuchillo no los reconoce, P14). Las
vistas están pensadas para un objeto en (0.80, 0). El objeto queda en la mano al terminar; para
soltarlo, abrir la pinza:

```bash
ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [right_finger_joint, left_finger_joint], points: [{positions: [0.016, -0.016], time_from_start: {sec: 1}}]}}"
```

### Tomar una bolsa por el asa (`bolsa_node`)

P17 en `docs/PENDIENTES.md`; guía en `docs/robocup/README.md` §8.1. Desde el 24-nov-2026 usa el
**modelo de puntos clave del equipo de visión** (YOLO11n-pose, una clase `bag_handle`): por cada
asa da una caja y 3 puntos, **base izquierda, punta y base derecha**. Lo entrenaron con 400
imágenes de Gazebo de tres bolsas hechas por ellos (tela cruda, tela negra y papel; 340 para
entrenar y 60 para validar). Con esas 60: mAP50 de las cajas 0.991 y de los puntos 0.986, ~8 ms
por imagen en la GPU del PC. Va en `ros2_ws/modelos/bolsa/best.pt` (en el repo desde el 29-nov).

**Desde el 1-dic-2026 es la versión 2 del mismo equipo** (`modelo_asa_v2.zip`, entrenada el
29-nov): misma clase y mismos 3 puntos, pero entrenada con imágenes sintéticas más variadas
(bolsas de formas, tamaños y ángulos al azar). En sus propias imágenes de validación, más
difíciles, da mAP50 de puntos 0.79. En las 60 imágenes de Gazebo de la versión 1 (que la v2 nunca
vio) rinde igual que la v1, que sí se entrenó con ellas: cajas 0.982 (v1 0.991), puntos 0.993
(v1 0.986), puntos mAP50-95 0.977 (v1 0.970). Agarrando la bolsa de papel en Gazebo, cada vez con
la simulación recién lanzada: **4 de 4** (asa encontrada a 0.36 m, levantada y sostenida después de
retraer, dedos frenados en 8.7-9.3 mm), lo mismo que la v1 el 24-nov. La v1 quedó en
`modelos/bolsa/anterior_2026-11-24/` (solo en el PC). Sin probar en fotos reales.

Es `agarre_node` (la misma clase `AgarreNode`, con otras vistas por defecto) con otra visión. El
nodo corre el modelo. Cada punto del asa se pasa a 3D con la profundidad: se toma la capa más
cercana a la cámara alrededor del punto, porque el asa es delgada y el píxel exacto puede ver lo
que hay detrás. Después `bolsa.py` mide el asa:
- el vértice es la punta;
- el eje va de una base a la otra;
- la boca es la base más baja;
- se valida que el asa sobresalga de la boca, que las bases estén a 5–40 cm y que la punta no se
  salga de la línea de las bases (un asa doblada no se toma desde arriba).

De las asas que sirven elige la más cercana a Milo. Después: previa 10 cm sobre el asa, bajada en
línea recta hasta tener el asa 12 mm adentro de los dedos (`metido`), cerrar del todo, subir 15 cm
y retraer sin girar.

```bash
./sim.sh brazo bolsa:=true octomap:=false     # terminal 1: bolsa de papel parada en el suelo
ros2 run andesrobot_arm bolsa_node            # terminal 2 (./sim.sh shell)
# opciones propias: -p modelo:=<.pt>  -p clase:=bag_handle  -p confianza_punto:=0.5
#                   -p radio:=6.0  -p metido:=0.012  -p minimo_frenado:=0.0005
#                   -p unir:=true  -p medidas_bolsa:=[0.32,0.17,0.33]
# y las de agarre_node (vistas, confianza, sobre, subir, retraer, velocidad...)
```

`bolsa:=true` pone `worlds/bolsa_prueba.sdf` en vez de la mesa. Es la bolsa de papel del equipo con
las medidas de su `asas.json`: cuerpo de 17 × 32 × 33 cm, asas en arco de 12 cm entre bases que
suben 9 cm, cordón de 8 × 8 mm. Es un solo cuerpo rígido de 0.3 kg, **con colisión** (sus modelos
solo se veían). Centro en x = 0.685 m; asas en x = 0.60 y 0.77 m. La genera
`scripts/crear_bolsa_sdf.py` (`--tipo bolsa_tela_cruda` para la de tela, `--x`, `--masa`). Publica
la pose de agarre en `/arm/bolsa/asa` para verla en RViz.

Cuidados:
- **Asas muy delgadas.** La cinta de la bolsa de tela mide 4 mm, y la pinza cerrada del todo
  deja 3 mm entre las caras. Cada dedo queda a solo 0.5 mm de su meta, y con la ganancia del
  controlador (10 000 N/m) eso es ~5 N de apriete, no 20. Con la bolsa de tela la tomó y la
  levantó, pero se resbaló al retraer (2 de 2). Por eso la bolsa de prueba es la de papel.
  `minimo_frenado` es 0.5 mm aquí (2 mm en `agarre_node`) para aceptar la cinta.
- **Qué ve el modelo.** Ve bien un asa recortada contra el suelo, y casi nunca una vista desde
  arriba contra la boca de la bolsa (del mismo color). Por eso a veces toma el asa de atrás; con
  la bolsa de papel, de asas bajas, eso no estorba.
- **La profundidad cubre menos que el color.** En la simulación la imagen de profundidad es de
  640 × 400 y la de color de 640 × 480: un punto en la franja de arriba de la imagen queda sin
  profundidad ("sin profundidad en algún punto"). Las vistas dejan el asa al medio.
- El modelo a veces pone una base 7–8 cm más arriba en el arco. Por eso la boca es la base más
  baja y se aceptan hasta 12 cm de desnivel entre las bases.
- Solo se probó con la bolsa en el suelo; falta una vista para una bolsa en la mesa.
- Todo es simulación. El modelo nunca vio fotos reales ni la imagen de nuestra cámara en la muñeca
  (sus imágenes son de una cámara fija).

**Resultado (24-nov-2026, Gazebo, simulación nueva en cada intento): 4 de 4.** Bolsa de papel
parada en el suelo, vistas por defecto. En los 4 encontró un asa (vértice a menos de 1.5 cm del
verdadero), la tomó, la levantó 15 cm y retrajo el brazo. Al terminar los dedos seguían frenados en
el cordón (8.9–11.4 mm) y la bolsa colgaba a 0.61 m del suelo. Tomó el asa cercana en 3 intentos y
la de atrás en 1.

## Cámara de la pinza (Orbbec Gemini Plus)

`./sim.sh brazo` monta la cámara detrás de la muñeca (`andesrobot_description/urdf/andesrobot.gripper_camera.xacro`,
malla `meshes/orbbec_gemini_plus.stl`) y pone una mesa con tres objetos frente a Milo
(`worlds/mesa_prueba.sdf`). Canales, con los mismos nombres que el driver real `OrbbecSDK_ROS2`
lanzado con `camera_name:=gripper_camera`:

| Topic | Qué es | Simulación |
|---|---|---|
| `/gripper_camera/color/image_raw` | imagen a color | 640×480 `rgb8`, FOV 71° |
| `/gripper_camera/depth/image_raw` | profundidad | 640×400 `32FC1` en metros, 0.25–2.5 m, FOV 67.9° |
| `/gripper_camera/depth/points` | nube de puntos con color | en `gripper_camera_depth_optical_frame` |
| `/gripper_camera/ir/image_raw` | infrarrojo | 640×400 `mono8` |

Cada uno trae su `camera_info`; todos a 15 Hz (`gripper_camera_rate` en el xacro; la real llega a
30). RViz los muestra en los paneles *Camara color / profundidad / infrarrojo* y la nube en 3D.
Guardar una imagen de cada canal (en otra terminal, `./sim.sh shell`):

```bash
ros2 run andesrobot_arm capturar_camara     # -> ~/milo_ws/ros2_ws/capturas/<fecha>/
```

Deja `color.png`, `ir.png`, `profundidad_mm.png` (16 bits en mm, como la real), `profundidad_vista.png`,
`nube.ply` y `resumen.txt`. Para que la cámara mire la mesa, mandar la pinza arriba de ella
apuntando 45° hacia abajo:

```bash
ros2 topic pub --once /arm/target_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: base_footprint}, pose: {position: {x: 0.5, y: 0.0, z: 1.4},
    orientation: {x: 0.3827, y: 0.0, z: 0.9239, w: 0.0}}}"
```

Montaje (desde el 7-nov-2026; antes iba sobre la cara superior de `link_6_1`): un soporte en L
atornillado a la **tapa trasera del eje 6** (la carcasa del motor de joint_6, parte de
`link_5_1`, x = +0.056 m) sube por encima de la carcasa; arriba va la bisagra y la cámara mira
hacia donde apunta la pinza, inclinada 20° hacia abajo (`gripper_camera_tilt`). Queda 16 cm
detrás del TCP y 10 cm por encima. La L (aluminio de 3 mm, 0.04 kg) es un diseño estimado: no
está fabricada ni pesada. Frames: `gripper_camera_mount` (bisagra), `gripper_camera_link` (cuerpo),
`gripper_camera_{color,depth,ir}_frame` (cada lente) y sus `_optical_frame` (Z adelante, los de los
mensajes).

Lo que cambia por ir detrás de la muñeca:
- **La pinza tapa el tercio de abajo de la imagen.** Con la L más baja (placa a 5 mm de la
  carcasa) tapaba la mitad y el objeto quedaba detrás de ella; por eso la bisagra está 3 cm más
  arriba. Los dedos se ven apenas (las puntas), el resto de la pinza es una mancha blanca abajo.
- **La cámara no gira con joint_6.** Para la misma pose del TCP, MoveIt puede elegir joint_6 ≈ 0
  o ≈ ±π (media vuelta, con el resto del brazo acomodado); con ±π la pinza queda igual pero la
  imagen sale **de cabeza** (medido: joint_6 = 2.99 rad). `arm_moveit_node` pide por eso
  \|joint_6\| ≤ 90° en cada meta (`joint_6_max`): la cámara queda con su «arriba» hacia el +Z del
  TCP, como antes. Con `moveit:=false` (`arm_ik_node`) eso no está y la imagen puede salir girada.
- **Ve más cerca.** Un objeto a 0.10 m delante de los dedos queda a 0.27 m de la cámara, dentro
  de la profundidad (desde 0.25 m). La manija a 5 cm (0.22 m) todavía no: ese tramo sigue a ciegas.

Diferencias con la cámara real: la profundidad real llega en mm (`16UC1`) con ruido y huecos, y el IR
real muestra el patrón de puntos del proyector; en Gazebo la profundidad es perfecta y el IR es una
imagen gris. Gazebo publica además `/gripper_camera/depth/color_sim/*`, que no existe en la real.

### Cámara real

Se conecta por USB y se usa sin simulador. Una vez en cada PC, instalar el permiso USB
(`docker/udev/README.md`). Después:

```bash
./robot.sh camara                  # profundidad con su propia lente, 640×400
./robot.sh camara alineada:=true   # profundidad y nube en el punto de vista de la lente de color, 640×480
./robot.sh camara rviz:=true       # además abre RViz con los tres canales
./robot.sh camara alineada:=true deteccion:=true   # + detección de objetos en vivo (ver abajo)
```

**Detección en vivo** (`deteccion_node`, 26-nov-2026): con `deteccion:=true` el launch de la cámara
también arranca `deteccion_node`, que unas 10 veces por segundo le pasa la imagen a color a
**YOLOE** (`modelos/yoloe-11s-seg.pt`, vocabulario abierto: se le dice qué buscar con palabras en
inglés, `clases:=can,cup,bottle`, **sin espacios**, porque `robot.sh` corta los argumentos en los
espacios) y abre una ventana (`rqt_image_view`) con la imagen con las cajas, la confianza y la
distancia de cada objeto. La distancia es la mediana de la profundidad en el centro de la caja
(`deteccion.py`, `test/test_deteccion.py`); con `alineada:=true` es exacta. Publica
`/arm/deteccion/imagen` y `/arm/deteccion/objetos` (JSON: clase, confianza, caja, distancia, punto
3D en el frame óptico de color). Otro modelo: `ros2 run andesrobot_arm deteccion_node --ros-args
-p modelo:=/ros2_ws/modelos/objetos/best.pt` (usa sus propias clases). Medido con la cámara real y
una lata de Red Bull de pie a 0,46 m: con `clases:=can,cup,bottle` la ve como «cup» en el 73 % de
las imágenes (confianza 0,25-0,62); con la lista larga por defecto (18 clases) baja a ~0,27-0,43 y
a veces confunde el piso con «toy»; el modelo del equipo de 27 clases no la ve. Desde el 27-nov `modelos/objetos/best.pt` es el
modelo del equipo entrenado con **fotos reales** (Roboflow v04, YOLO11n, mismas 9 clases, mAP50
0,88 en su prueba; `model_info.json` al lado): en las 4 capturas reales ve la lata como `redbull`
con 0,89-0,92, también de pie vista desde arriba, sin cajas falsas. Antes (26-nov) era el de
**9 clases** del equipo del 15-nov (ahora en `objetos/anterior_2026-11-15/`; el de 27 quedó en
`objetos/anterior_2026-11-09/`), que se prueba en vivo con `modelo:=objetos`: ve la lata como
`redbull` (0,65) cuando se la muestra de lado, con la etiqueta a la vista, pero no de pie vista
desde arriba (solo la tapa), y a veces marca `bag` (~0,3) sobre el piso. Todavía no mueve el
brazo hacia lo que ve (eso es `objeto_node` / `agarre_node`).

Para ver las imágenes conviene usar esa opción de RViz, porque sus paneles vienen en **Best Effort**.
Con un `rviz2` abierto aparte, en su modo por defecto (*Reliable*), las imágenes bajaron de 30 a menos
de 2 Hz al cabo de unos minutos, también para los demás nodos; al cerrarlo volvieron a 30 Hz. Con
`rviz/camara_real.rviz` se mantuvieron en ~30 Hz durante los 6 minutos medidos. Si abres otro RViz,
cambia en cada panel *Topic → Reliability Policy* a *Best Effort*.

Lanza `launch/camara_real.launch.py`: el driver `orbbec_camera` (`docker/camara.repos`, con el parche
de `docker/parches/`) con los mismos topics y frames que la simulación. `capturar_camara` funciona
igual, en otra terminal con `./robot.sh shell`. Medido el 30-10-2026, con la cámara a ~2 m de una
superficie oscura:

| Topic | Real |
|---|---|
| `/gripper_camera/color/image_raw` | 640×480 `rgb8`, 30 Hz |
| `/gripper_camera/depth/image_raw` | 640×400 `16UC1` en mm, 30 Hz; solo 20–30 % de píxeles con dato en esa escena |
| `/gripper_camera/depth/points` | 30 Hz, sin color (en Gazebo sí trae color) |
| `/gripper_camera/ir/image_raw` | 640×400 `mono16`, 30 Hz (en Gazebo, `mono8`) |

Intrínsecos de fábrica: profundidad fx = fy = 477.6, cx = 321.0, cy = 201.2 (640×400); color
fx = fy = 455.1, cx = 327.0, cy = 243.9 (640×480). La cámara no tiene IMU y se conecta por USB 2.0.
Falta medir la calidad a la distancia de trabajo del brazo (0.2–1 m), y no hay calibración mano-ojo:
el montaje del URDF es el del diseño, no uno medido.

## Brazo real (Arduino Mega)

En palabras simples: en la simulación los motores los mueve Gazebo; en el robot real, un Arduino
Mega que recibe las posiciones por el cable USB y genera los pulsos para los 6 drivers TB6600 (y la
señal del servo de la garra). `brazo_real_node` se hace pasar por los controladores de la
simulación: ofrece las mismas acciones (`/arm_controller/follow_joint_trajectory` y
`/gripper_controller/follow_joint_trajectory`) y publica `/joint_states`, así que MoveIt,
`arm_moveit_node`, `agarre_node`, etc. no cambian. El firmware, los pines, el protocolo y cómo
probar están en [`firmware/README.md`](../../../../firmware/README.md).

| Pieza | Qué hace |
|---|---|
| `firmware/brazo_mega/brazo_mega.ino` | Arduino (v2): cuenta pasos, mueve las 6 articulaciones a la vez con rampa de aceleración (trapecio en las pruebas a mano, seguimiento con aceleración acotada para ROS), perro guardián (para si el PC calla 0.5 s), servo |
| `andesrobot_arm/brazo_real.py` | sin ROS: radianes ↔ pasos, comandos y respuestas, interpolación de la trayectoria, ángulo del servo ↔ dedos, el puerto serie (`Enlace`, con `termios`) y `ArduinoFalso`; probado en `test/test_brazo_real.py` |
| `andesrobot_arm/brazo_real_node.py` | el puente: cada 50 ms manda `G` con dónde tiene que estar el brazo 50 ms después y lee `E` para `/joint_states`; rechaza trayectorias que muevan el lift (el Arduino no lo mueve) y avisa si piden más velocidad que la del firmware |
| `config/brazo_real.yaml` | pasos por vuelta, micropasos, reducción (38.4), sentido y cero de cada articulación, y los ángulos del servo (abierta/cerrada); los no medidos dicen SUPUESTO |
| `launch/brazo_real.launch.py` | `robot_state_publisher` + `brazo_real_node` + `move_group` + `arm_moveit_node` (grupo `brazo_sin_lift`, velocidad al 15 %) + marcador y RViz; usa las mismas funciones de URDF y MoveIt que `arm_sim.launch.py`. `lift:=` fija la altura sin elevador (por defecto −0.047 m = base del brazo a 0,88 m del suelo, medido 25-nov-2026); `parte:=driver` (solo `brazo_real_node`, en la Jetson) / `parte:=pc` (el resto, `./robot.sh brazo-pc`) lo reparte en dos computadores por ethernet (`firmware/README.md`, paso 10) |
| `andesrobot_arm/seta.py` | la seta de emergencia por GPIO de la Jetson (línea 144, pin 7 del header): `gpioget` cada 50 ms, 3 lecturas en 0 para darla por presionada, una en 1 para soltarla, presionada si no se puede leer 1 s (y al arrancar, hasta leer un 1). `brazo_real_node` con `seta_linea:=144` manda `X`, corta la trayectoria, rechaza las nuevas (brazo y garra) y publica `/arm/seta`; probado en `test/test_seta.py` y con un `gpioget` falso |
| `andesrobot_arm/rutina_node.py` | ventana **«Grabar y reproducir»**: se lleva el brazo a mano (sliders o marcador) por las poses de un agarre y en cada una se aprieta *Guardar punto* (6 ángulos + garra); *REPRODUCIR* repite todo: los puntos seguidos con la misma garra van en una sola trayectoria y donde la garra cambia el brazo llega primero y después abre o cierra (`rutina.py`, `test/test_rutina.py`); *Guardar/Abrir archivo* en `ros2_ws/rutinas/`. Sin cámara ni chequeo de choques. La abre `./robot.sh brazo-pc` (`rutina:=true`). Pedido del orquestador: recibe `/garra/agarrar` (`std_msgs/String`, el objeto), reproduce `rutinas/<objeto>.yaml` (o la cargada), va a la pose retraída (`rutinas/retraida.yaml`, botón *Guardar pose retraída*) sin soltar y publica `/garra/tiene_objeto` (`std_msgs/Bool`, `True` = terminó y se retrajo; `False` = no pudo) |
| `andesrobot_arm/sliders_node.py` | una ventana con un slider por articulación (grados; mm para la garra y, en simulación, el lift) y botones Parar / Leer posición / Todo a cero / Abrir / Cerrar garra. Al **soltar** un slider manda esa meta como trayectoria de un punto a `/arm_controller`, lenta (`velocidad` 0.1 rad/s); sin chequeo de choques. Topes leídos de `/robot_description`; cuentas en `sliders.py` (`test/test_sliders.py`). `brazo_real.launch.py sliders:=true` |
| `ros2_ws/src/drivers/brazo_driver/` | el driver del **control de Xbox** del equipo (nativo en la Jetson, sin MoveIt: una articulación a la vez, RT hombre muerto, la misma seta), con la garra en el joystick derecho (del equipo) y el puerto sin HUPCL agregado al integrarlo; ver `firmware/README.md` |
| `andesrobot_arm/arduino_falso.py` | `ros2 run andesrobot_arm arduino_falso`: un Arduino de mentira en `/tmp/arduino_falso` para probar todo lo anterior sin hardware |

Fórmula: pasos = signo · (q − cero) · pasos_motor · micropasos · reducción / 2π; con 200 pasos, 1/8 y
38.4:1 son 9779 pasos/rad (170.7 pasos/°). El grupo de MoveIt `brazo_sin_lift` (SRDF, cadena
`lift_carriage_link_1` → `gripper_tcp`) es el brazo sin el lift; la simulación sigue usando
`brazo`. La velocidad máxima del firmware (2000 pasos/s ≈ 0.2 rad/s) es menor que la de
`joint_limits.yaml` con la escala de siempre (0.5 rad/s), por eso el launch real baja
`velocity_scaling` a 0.15.

```bash
./robot.sh brazo                                   # Arduino en /dev/arduino_brazo (o ARDUINO=/dev/ttyUSB0)
ros2 run andesrobot_arm arduino_falso              # sin hardware, en el contenedor
ros2 launch andesrobot_arm brazo_real.launch.py puerto:=/tmp/arduino_falso
./robot.sh brazo moveit:=false sliders:=true      # una articulación a la vez, sin MoveIt (calibrar)
ros2 run andesrobot_arm sliders_node --ros-args -p use_sim_time:=true -p lift:=true   # en ./sim.sh brazo
```

Los sliders (24-nov-2026) se probaron con el Arduino falso (una articulación, cambio de meta a
mitad de camino: cancela y manda la nueva; garra en espejo; «Todo a cero»; Ctrl+C del launch
cierra la ventana) y en Gazebo sin ventanas (joint_1 20°, joint_2 −15° y lift −50 mm llegan;
garra). Si el brazo está quieto, al soltar un slider las demás articulaciones se mandan a donde
**están** (lo medido), no a donde quedaron sus sliders: si MoveIt lo movió entretanto, no vuelve
atrás. Con el brazo real todavía no.

Probado el 23-nov-2026 con el Arduino falso y **con el Arduino real sin el brazo** (sin drivers ni
motores): `firmware/prueba_exigente.py` 23 de 23 con el firmware v2 (latencia 4.3 ms, pasos
exactos, rampa medida 4200 pasos/s² de 4000 pedidos, las 6 a 2000 pasos/s a la vez, perro
guardián, 30 s de seguimiento tipo ROS sin errores, error ≤ 0.4°); MoveIt deja la pinza a 0.8 mm
de la pose pedida según la cuenta de pasos; trayectoria directa, rechazo del lift, garra y aviso de
velocidad OK; matar el nodo a mitad de camino deja al Arduino frenado y con su cuenta. El puerto se
abre sin `HUPCL` para que el Arduino no se reinicie (y pierda la cuenta) cada vez que se reconecta
(detalle en `firmware/README.md`). Pendiente (P19): los motores reales (sentido, micropasos,
qué aceleración aguantan sin perder pasos), el rango del servo, homing.

## Tópicos e interfaz con los otros equipos (`/arm/`)

En palabras simples: cada equipo de Milo usa un prefijo para sus tópicos, así se sabe de quién es
cada mensaje: `/base/` (estructura y electrónica), `/nav/` (navegación), `/vision/` (visión),
`/arm/` (brazo y garra, nosotros), `/hri/` (interacción) y `/orquestador/`. La lista sale de la
"ficha" del documento de la líder, resumida por HRI en `docs/contratos_externos.md` de su
repositorio `AndesRobot-Oficial/Human-Robot-Interaction`. Desde el 16-nov-2026 los tópicos
propios del brazo llevan `/arm/`:

| Antes | Ahora | Tipo | Quién publica → quién lee |
|---|---|---|---|
| `/arm_target_pose` | `/arm/target_pose` | PoseStamped | marcador de RViz, `objeto_node`, `manija_node`, scripts → `arm_moveit_node` / `arm_ik_node` |
| `/objeto/{punto,pose_previa,marcadores,distancia,punto_tcp,pose,medidas}` | `/arm/objeto/...` | ver `objeto_node` | `objeto_node` → `agarre_node`, RViz |
| `/manija/{agarre,pose_previa,marcadores,distancia,agarre_tcp}` | `/arm/manija/...` | ver `manija_node` | `manija_node` → RViz, scripts |
| `/bolsa/asa` | `/arm/bolsa/asa` | PoseStamped | `bolsa_node` (borrador) |
| — | `/arm/seta` | Bool | `brazo_real_node` (con `seta_linea:=144`) → quien quiera saber si la seta está presionada (true) |

No cambian: los de la cámara (`/gripper_camera/...`, mismos nombres que el driver real), los de
los controladores (`/arm_controller/...`, `/gripper_controller/...`, nombres de ros2_control),
los de MoveIt (`/move_action`, `/execute_trajectory`, `/compute_cartesian_path`,
`/planning_scene`) y los de las pruebas en Gazebo (`/puerta/joint_states`, `/caja_suelta/odom`).

**Lo que ya está** (28-nov-2026, con los nombres que usa hoy el código de HRI, no los de la
ficha): `rutina_node` escucha `/garra/agarrar` (`std_msgs/String` con el objeto), reproduce la
rutina grabada de ese objeto, se retrae y avisa en `/garra/tiene_objeto` (`std_msgs/Bool`).
Probado con el Arduino falso (rutina + garra + retraída en 8 s, `True`; objeto sin rutina,
`False`), no con el brazo real ni con el orquestador corriendo. `/garra/entregar`/`entregado` y
`/garra/proceder` (la bolsa) siguen sin hacer.

**Lo que la ficha le pide al brazo** (para el orquestador de HRI). Nada de esto está hecho
todavía:

| Interfaz | Tipo | Campos | Con qué se haría |
|---|---|---|---|
| `/arm/gripper_state` | tópico `GripperState.msg` | state (open, closed, holding_object), object_detected | `agarre.hay_objeto` + comprobación con la profundidad (pendiente) |
| `/arm/pick_object` | acción `PickObject.action` | target_pose, mode (grasp \| handover) → success | `agarre_node` / `bolsa_node` |
| `/arm/move_to_pose` | acción `MoveArmToPose.action` | pose_name o look_target → success | `arm_moveit_node` con poses con nombre |
| `/arm/point_to` | acción `PointTo.action` | PointStamped → success | — |
| `/arm/open_door` | acción `OpenDoor.action` | handle_pose, direction (pull \| push) → success | `manija_node` + empujar |
| `/arm/gesture` | acción `Gesture.action` | wave, point, nod → success | — |
| `/arm/place_object` | acción `PlaceObject.action` | no confirmado en la ficha (HRI lo pide para dejar la bolsa) | — |

Y de visión, lo que le sirve al brazo: `/vision/detect_handle` (servicio: door_pose → found,
handle_pose, handle_type) y `/vision/detect_bag` (→ bag_pose, found). Ojo: el código de HRI
(`hri_orchestrator/config/topicos.yaml`) todavía usa `/garra/agarrar` (String con la clase),
`/garra/tiene_objeto` (Bool), `/garra/entregar`, `/garra/entregado` y `/garra/proceder` (Bool,
la bolsa), y de visión `/detected_object` y `/object_position`, sin prefijo: hay que acordar con
HRI que use los nombres `/arm/...` de la ficha (en su diseño basta cambiar el yaml). Las poses de
visión vienen en el frame de la cámara; nuestros nodos las pasan a `base_footprint` con TF2.

## Qué corre

![Lazo cerrado del brazo](figuras/fig_lazo_cerrado.png)

Lazo de control con la IK propia (`moveit:=false`), de la orden al movimiento y de vuelta: la IK
parte de `/joint_states`, el controlador compara la posición pedida con la medida a 100 Hz, y la
cámara (pendiente: el detector y `manija_node` ya existen, sin probar, pero todavía no cierran el
lazo) cerrará el lazo de percepción. En Gazebo el controlador manda velocidad corregida por el error
de posición (desde el 7-nov; antes, con mando por posición, la medida era la orden misma): ver
«Limitaciones». Se genera con `scripts/fig_lazo_cerrado.py` (solo matplotlib). El mismo lazo con
MoveIt 2, que es lo que corre por defecto: figura C del informe, `scripts/fig_lazo_moveit.py`.

| Pieza | Qué hace |
|---|---|
| `arm_sim.launch.py` | xacro con `lock_arm:=false arm_control:=true gripper_camera:=true` → Gazebo, spawn de Milo y la mesa (o la puerta), controladores, MoveIt (`moveit:=true`), nodos, RViz |
| `move_group` | MoveIt 2: escena de planificación (robot + mesa + OctoMap), IK (KDL), planificador (OMPL) y ejecución vigilada; configuración en `andesrobot_moveit_config` |
| `arm_moveit_node` | escucha `/arm/target_pose` y se lo pide a MoveIt (acción `/move_action`); publica la mesa en la escena |
| `arm_controller` | `JointTrajectoryController`: `vertical_lift_joint` + `joint_1..6` en una sola trayectoria, con tolerancias de meta (aborta si una articulación no llega; ver «Limitaciones») |
| `gripper_controller` | `JointTrajectoryController`: `right_finger_joint` (el izquierdo lo copia Gazebo, `mimic`) |
| `arm_ik_node` | (con `moveit:=false`) escucha `/arm/target_pose`, resuelve la IK propia y manda la trayectoria, sin revisión de choques |
| `arm_marker_node` | marcador en RViz sobre `gripper_tcp`; al soltar publica en `/arm/target_pose` (frame `base_footprint`) |
| `capturar_camara` | guarda una imagen de cada canal de la cámara de la pinza (`ros2 run andesrobot_arm capturar_camara`) |
| `scripts/prueba_gazebo.sh` | prueba de humo sin ventanas (ver «Usarlo») |
| `objeto_node` | detecta un objeto del reglamento (`clase`, por ejemplo `cup`) con `modelos/objetos/best.pt` y lleva la pinza frente a él (ver «Objetos sobre la mesa») |
| `scripts/descargar_objetos.py` | baja los objetos del catálogo `config/objetos.yaml` (Gazebo Fuel y YCB) y los deja listos para Gazebo |
| `scripts/evaluar_objetos.py` | pone cada objeto solo en la mesa, lo mira desde 3 vistas y anota si el modelo lo reconoce (CSV) |
| `scripts/evaluar_grupos.py` | lo mismo con los 5 grupos de objetos de la prueba del equipo, varios a la vez en la mesa |
| `scripts/generar_dataset_manija.py` | fotos de la manija ya etiquetadas, con variantes al azar de la puerta |
| `scripts/entrenar_manija.py` | afina YOLO (pose, máscara o caja) con esas fotos |
| `scripts/figuras.py`, `fig_*.py` | figuras de la geometría y de los lazos de control (ver «Geometría») |

Parámetros de `arm_ik_node`:

| Parámetro | Default | Uso |
|---|---|---|
| `use_lift` | true | false = IK de 6 articulaciones en `arm_base_link_1`, el lift no se mueve |
| `lift_weight` | 10.0 | peso del lift en la IK: mayor = lo mueve menos |
| `position_only` | false | ignorar la orientación del objetivo |
| `max_joint_velocity` / `max_lift_velocity` | 0.5 rad/s / 0.1 m/s | para calcular la duración |
| `min_duration` | 1.0 s | duración mínima de cada movimiento |

## Geometría (del URDF, frame `base_footprint`)

| | |
|---|---|
| ![Vista 3D](figuras/fig_3d.png) | ![Cadena del brazo](figuras/fig_cadena.png) |
| ![Vista lateral](figuras/fig_lateral.png) | ![Vista frontal](figuras/fig_frontal.png) |

Robot completo (brazo vertical, lift en 0; rev. 1 del modelo, 8-nov): 0.558 m de largo
(x = −0.122 … 0.436), 0.504 m de ancho, 1.786 m de alto. Sin el brazo: 1.510 m (la cabeza). Lidar a
0.370 m. Ruedas: 0.3604 m entre centros según `ROBOT.md` (las mallas dan 0.3125: lo revisa el equipo de
la base).

- Brazo: hombro → codo 0.350 m, codo → muñeca 0.325 m; joint_4 → joint_5 → joint_6: 0.064 + 0.064 m.
- `gripper_tcp`: 0.102 m hacia −X de `link_6_1`, centro de las caras internas de los dedos
  (x = −0.083 … −0.121, punta en −0.1224). Apertura de la pinza: 0.017 + 2·q (3 … 49 mm).
- `arm_base_link_1` con lift en 0: (0.1225, 0, 0.927); `joint_1` en el mismo punto (sin la base
  redonda impresa desde la rev. 1: antes iba 37 mm arriba). Hombro (joint_2): z = 0.583 … 1.583 m
  según el lift.
- Con joint_1 = 0, los ejes de joint_2, 3, 4 y 6 son paralelos a X: el brazo se dobla hacia los
  costados. Para trabajar al frente, joint_1 gira.
- La muñeca **no es esférica** (joint_4 y joint_6 paralelos, a ~9 cm): no hay IK cerrada.

Alcance del TCP (muestreo aleatorio de 60 000 configuraciones, sin choques ni límites reales):

| Lift | Alturas del TCP | Alcance horizontal máx. (desde `base_footprint`) |
|---|---|---|
| −0.4 m | suelo … 1.45 m | 0.95 m |
| 0.0 m | 0.17 … 1.84 m | 0.96 m |
| +0.6 m | 0.78 … 2.44 m | 0.95 m |

Al frente (x máx.): 0.52 m a ras del suelo, 0.77 m a 0.30 m de altura, 0.89 m a 0.75 m, 0.93 m a 1.0 m.

![Alcance del TCP para tres alturas del lift](figuras/fig_alcance.png)

Las figuras y `figuras/medidas.json` salen de `scripts/figuras.py`, que lee el URDF y las mallas:
si cambia el xacro, regenerarlas (dentro del contenedor, `./sim.sh shell`):

```bash
source /ros2_ws/install/setup.bash && cd /ros2_ws/src/andesrobot_arm
python3 scripts/figuras.py docs/figuras
```

## Métodos y ecuaciones

**Cinemática directa** (`kinematics.py`): producto de transformaciones leídas del URDF,
`T(q) = Π T_origin,i · M_i(q_i)`, con `R_origin = Rz(yaw)·Ry(pitch)·Rx(roll)`,
`M_rot = Rodrigues(eje, q)` y `M_pris = traslación q·eje`.

**Jacobiano geométrico**: rotativa `J_i = [z_i × (p_tcp − p_i); z_i]`, prismática `J_i = [z_i; 0]`.

**Cinemática inversa** (DLS ponderado, `ArmKinematics.ik`):

- Error: `e = [p_d − p ; log(R_d·Rᵀ)]` (el segundo es el vector de rotación eje·ángulo).
- Paso: `Δq = W⁻¹Jᵀ(J W⁻¹Jᵀ + λ²I)⁻¹ e`, recortado a ‖Δq‖ ≤ 0.5; λ = 0.01.
  `W` = peso por articulación (el lift lleva 10: con 7 articulaciones hay infinitas soluciones
  y así prefiere mover el brazo).
- Límites: se recorta a los del URDF; si el rango es una vuelta completa (los ±π provisorios),
  el ángulo da la vuelta en vez de recortarse.
- Converge con ‖e_p‖ < 0.1 mm y ‖e_R‖ < 1 mrad. Primer intento desde la posición actual; si
  falla, hasta 20 reinicios al azar dentro de los límites.

**Duración de la trayectoria**: `T = max(min_duration, max_i |Δq_i| / v_i)`.

## Limitaciones

- **Límites provisorios** (±π, 20 N·m, 1 rad/s): la IK puede devolver posturas que el brazo real no hace.
  Cambiar `arm_effort`/`arm_velocity` y los topes de cada articulación (`joint_N_lower`/`joint_N_upper`, que
  por defecto valen `arm_lower`/`arm_upper`) en `andesrobot.urdf.xacro`. Cómo medirlos: `docs/medicion_brazo.md`.
- **Giros largos cerca de ±π**: una articulación no puede pasar de ±π, así que si el objetivo queda
  "al otro lado" da casi una vuelta completa. Ejemplo medido: `joint_1` de 3.05 a −3.03 rad recorre
  6.08 rad en 12.2 s en vez de 0.2 rad. Se arregla con los topes reales.
- **Sin revisión de choques (solo con `moveit:=false`)**: la IK propia no sabe dónde están el
  chasis, la columna ni la mesa, y el brazo va directo a la solución. Con MoveIt (el default) los
  choques se evitan antes de mover. `arm_controller` tiene **tolerancias de meta**
  (`config/arm_controllers.yaml`: 0.02 rad por articulación, 5 mm el lift, 1 s de margen): si una
  articulación no llega, aborta y `arm_ik_node` avisa *"el brazo no llegó… ¿chocó con algo?"*. Pero
  en Gazebo eso **casi nunca pasaba**: con el mando por posición (hasta el 7-nov) las
  articulaciones eran infinitamente rígidas y un choque no frenaba el brazo, sino que movía al robot
  entero; con el mando por velocidad no se volvió a medir. Medido el 17 de octubre de 2026: la pinza mandada 2 cm dentro del tablero de la mesa (desde arriba y desde el costado) «llega»
  al milímetro, y la base queda inclinada 3° y corrida 3.5 cm hacia atrás. El abort del 9 de octubre
  (la mesa frenó la pinza a 6 mm) fue un caso afortunado. Las tolerancias quedan como red de
  seguridad para el robot real con encoders; la protección de verdad es planificar con revisión de
  choques, que es lo que hace MoveIt 2 (el default). La pinza no tiene tolerancia a propósito: al
  agarrar, los dedos quedan frenados.
- **Muñeca distinta al EB300**: el DH oficial del fabricante tiene d₄ = 122, d₅ = 99 y d₆ = 57 mm; el
  URDF (del CAD del equipo), 89.6, 89.5 y 41 mm. El brazo y el antebrazo sí coinciden. Hay que medir
  el brazo real antes de confiar en la posición de la pinza al centímetro.
- **Masas aproximadas**: los motores están (links `motor_joint_N`), pero los reductores EBA valen 0 y
  las piezas impresas se calcularon como ABS macizo.
- **Cámara ideal**: Gazebo da una profundidad perfecta (sin ruido, sombras ni huecos) y un IR sin el
  patrón del proyector. Ver «Cómo hacer realista la profundidad» en el informe (sección 14).
- **Mando por velocidad, no por esfuerzo**: desde el 7-nov el brazo va por velocidad (antes por
  posición, y un objeto agarrado no subía con la pinza). Gazebo sigue fijando la velocidad pedida
  sin límite de fuerza, así que un choque probablemente siga sin frenar el brazo (no medido); para
  eso, y para un brazo como el real, habría que pasar a esfuerzo con PID (P10).
- **La base resbala** ~1 mm con cada movimiento del brazo (ver «Detectar la manija»): en tareas
  largas Milo se va corriendo de su lugar. Causa medida: el solver de ODE (50 iteraciones) no logra
  frenar las ruedas, que ruedan de a poco; con `<iters>200</iters>` en el mundo desaparece
  (`scripts/deriva_base/README.md`); aplicado en los dos mundos el 5-nov-2026.
- `simple_collision:=true` deja al brazo sin colisión propia (y una caja fija donde estaría el brazo
  bloqueado): por eso `arm_sim.launch.py` usa las mallas por defecto.
- `gazebo_ros2_control` (Humble) no puede leer un URDF con comentarios XML: `arm_sim.launch.py` los
  borra antes de publicar `/robot_description`. No reemplazar por `rsp.launch.py` sin eso.
