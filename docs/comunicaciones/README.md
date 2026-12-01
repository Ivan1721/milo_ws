# Comunicaciones de MILO entre equipos

> **En palabras simples.** MILO no es un solo programa: son muchos programas chicos (**nodos** de
> ROS 2) repartidos en varios computadores, y cada equipo escribió los suyos. Se hablan dejando
> mensajes en **tópicos** (como buzones con nombre: uno escribe, cualquiera lee), pidiendo cosas
> por **servicios** (pregunta y respuesta al tiro) o por **acciones** (un encargo largo, con
> avance y resultado, como "ve a la cocina"). Para que se entiendan tienen que coincidir tres
> cosas: el **nombre** del buzón, el **tipo** de mensaje (qué campos trae) y estar en la misma
> **red de ROS** (mismo `ROS_DOMAIN_ID`). Este documento dibuja cómo está hoy (28-nov-2026), cómo
> debería quedar y qué falta acordar.

Fuentes: el código de este repo (brazo, y la navegación del equipo en `milo_mapeo` y
`externos/`), el repo de HRI (`AndesRobot-Oficial/Human-Robot-Interaction`: `config/topicos.yaml`,
`docs/arquitectura.md`, `docs/contratos_externos.md` con la ficha de la líder) y el respaldo de la
Jetson del 27-nov. De **Visión** no hay código en este repo: lo suyo está escrito según lo que HRI
espera recibir, falta que ellos lo confirmen.

**Leyenda** de las tablas: ✅ existe y coincide en los dos lados · ⚠️ existe pero no coincide
(nombre, tipo o red) · ❌ falta hacerlo.

## 1. Dónde corre cada cosa

```mermaid
flowchart LR
  subgraph PC["PC del brazo (Docker «milo», network host)"]
    direction TB
    rsp_pc["robot_state_publisher<br/>(URDF con brazo móvil)"]
    moveit["move_group + arm_moveit_node<br/>+ marcador de RViz"]
    ventanas["sliders_node · rutina_node"]
    camara_n["orbbec_camera + deteccion_node"]
  end
  subgraph ORIN["Jetson Orin Nano (ROS nativo, sin Docker)"]
    direction TB
    base_n["base_driver_node<br/>(hoverboard_bridge)"]
    lidar_n["rplidar_node + filtro_lidar"]
    nav_n["slam_toolbox o AMCL + Nav2<br/>+ twist_mux"]
    rsp_orin["robot_state_publisher<br/>(URDF con brazo FIJO)"]
    brazo_drv["brazo_real_node (parte:=driver)<br/>o brazo_driver (Xbox)"]
  end
  subgraph HRI["Computador de HRI (Docker «hri»)"]
    orq["task_orchestrator_node<br/>+ voz, LLM, BERT, timbre"]
  end
  subgraph VIS["Visión (por confirmar)"]
    vis_n["detección de personas<br/>y objetos"]
  end

  ard_b["Arduino Mega del brazo<br/>(USB serie)"]
  ard_h["Hoverboard<br/>(USB serie)"]
  lid["RPLIDAR C1 (USB)"]
  gem["Orbbec Gemini Plus (USB 3)"]
  seta["Seta (GPIO pin 7)"]

  PC <-- "ethernet 10.43.0.x<br/>ROS_DOMAIN_ID=7" --> ORIN
  HRI <-. "¿qué red?<br/>hoy ROS_DOMAIN_ID=12" .-> ORIN
  VIS <-. "¿qué red y qué computador?" .-> ORIN
  brazo_drv --- ard_b
  base_n --- ard_h
  lidar_n --- lid
  camara_n --- gem
  base_n --- seta
  brazo_drv --- seta
```

| Computador | Qué corre | Cómo se lanza | Red de ROS |
|---|---|---|---|
| PC del brazo | MoveIt, RViz, sliders, grabar y reproducir, cámara de la pinza y detección | `./robot.sh brazo-pc` (Docker) | `ROS_DOMAIN_ID=7`, ethernet compartida 10.43.0.1 |
| Jetson Orin | ruedas, lidar, mapeo o navegación, seta; el driver del brazo cuando el Arduino está ahí | `jetson/robot.sh` (nativo); `brazo_real.launch.py parte:=driver` por SSH | `ROS_DOMAIN_ID=7`, FastDDS; 10.43.0.146 por cable y hotspot WiFi 10.42.0.1 |
| Computador de HRI | orquestador, voz, LLM, BERT | `docker compose up` de su repo | **`ROS_DOMAIN_ID=12` por defecto** ⚠️ |
| Visión | (no se sabe) | — | — |

Si el Arduino del brazo está enchufado al PC (USB de la Orin sin corriente desde el 27-nov),
`brazo-pc` corre también el driver en el PC y **no hay seta** para el brazo.

## 2. Nodos y tópicos de cada equipo

### Base y navegación (Jetson, código del equipo en `milo_mapeo` y `externos/`)

```mermaid
flowchart LR
  teclado["teleop / Xbox"] -- "/cmd_vel_teleop_crudo" --> lim["limitar_teleop"]
  lim -- "/cmd_vel_teleop (Twist)" --> mux["twist_mux"]
  ctrl["controller_server<br/>behavior_server"] -- "/cmd_vel_nav" --> vs["velocity_smoother"]
  vs -- "/cmd_vel_suave" --> cm["collision_monitor"]
  cm -- "/cmd_vel_nav_seguro" --> mux
  mux -- "/cmd_vel (Twist)" --> base["base_driver_node"]
  base -- "/base/odom, /odom (Odometry)<br/>TF odom→base_footprint" --> amcl["AMCL o slam_toolbox"]
  base -- "/joint_states (ruedas)" --> rsp["robot_state_publisher"]
  base -- "/base/emergency_stop (Bool, latched)" --> aviso["aviso_parada"]
  lidar["rplidar_node"] -- "/scan" --> filtro["filtro_lidar"]
  filtro -- "/scan_filtered" --> amcl
  amcl -- "TF map→odom" --> bt["bt_navigator"]
  bt -- "acción /navigate_to_pose" --> ctrl
```

### Brazo (nosotros; PC + driver en la Jetson o en el PC)

```mermaid
flowchart LR
  marcador["arm_marker_node<br/>(RViz)"] -- "/arm/target_pose (PoseStamped)" --> amn["arm_moveit_node"]
  amn -- "acción /move_action" --> mg["move_group"]
  mg -- "acción /arm_controller/follow_joint_trajectory" --> drv["brazo_real_node"]
  sl["sliders_node"] -- "misma acción" --> drv
  rut["rutina_node"] -- "acciones del brazo y de la garra" --> drv
  drv -- "/joint_states (brazo + dedos)" --> rsp["robot_state_publisher"]
  drv -- "/arm/seta (Bool)" --> sl
  sl -- "servicio /arm/fijar_cero" --> drv
  cam["orbbec_camera"] -- "/gripper_camera/color, depth, ir" --> det["deteccion_node"]
  det -- "/arm/deteccion/imagen, /arm/deteccion/objetos (JSON)" --> visor["rqt_image_view"]
  hri["orquestador HRI"] -- "/garra/agarrar (String)" --> rut
  rut -- "/garra/tiene_objeto (Bool)" --> hri
```

### HRI (orquestador)

Internos, todos `std_msgs` (JSON dentro de un `String` cuando hace falta más de un dato):
`/hri/say`, `/hri/hablando`, `/hri/escuchar`, `/hri/speech_text`, `/hri/llm/{entrada,salida}`,
`/hri/bert/{entrada,salida}`, `/hri/timbre/activar`, `/hri/doorbell_detected`,
`/orquestador/iniciar` (Bool) y `/orquestador/estado` (String, en qué paso va).

## 3. Lo que cruza entre equipos

Son los únicos mensajes que tienen que acordarse; lo interno de cada equipo da lo mismo.

| De → a | Interfaz | Tipo | Hoy | Estado |
|---|---|---|---|---|
| HRI → Navegación | acción `/nav/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 la sirve en **`/navigate_to_pose`** (sin `/nav/`); entre los dos va `puente_nav` (29-nov), que `./robot.sh todo navegar` lanza solo | ✅ con el puente (probado con la navegación simulada) |
| HRI → Visión | `/vision/registrar_persona` → `/vision/persona_registrada` | `String` (ID `invitado_1`) | lo espera HRI; en el repo de Visión (`Computer_Vision`, 15-nov) no hay ningún nodo de ROS para personas | ❌ no existe |
| HRI → Visión | `/vision/buscar_objeto` → `/detected_object` + `/object_position` | `String` (clase) → `String` + `geometry_msgs/Point` | `detect.py` de Visión publica `detected_object` y `object_position` siempre (no escucha `buscar_objeto`), con una RealSense propia; `Point` no dice en qué frame ni de cuándo; y los nombres de clase no calzan (ver §5, punto 4) | ⚠️ |
| HRI ← Visión | `/vision/persona_al_frente`, `/vision/personas_sofa` | `String`, `String` (JSON `{ID: lado}`) | lo espera HRI; no está en el repo de Visión | ❌ no existe |
| HRI → Brazo | `/garra/agarrar` | `std_msgs/String` (clase de `nombres.yaml` de HRI, p. ej. `redbull`) | `rutina_node` lo escucha (28-nov) y busca `rutinas/redbull.yaml` | ✅ (probado con el orquestador de HRI y el Arduino falso) |
| Brazo → HRI | `/garra/tiene_objeto` | `std_msgs/Bool` (`true` = agarró y se retrajo) | `rutina_node` lo publica | ✅ (ídem) |
| HRI → Brazo | `/garra/entregar` → `/garra/entregado` | `Bool` → `Bool` | `rutina_node` (29-nov): `rutinas/entregar.yaml` si existe, abre la garra, espera 3 s, avisa y se recoge | ✅ (ídem) |
| HRI → Brazo | `/garra/proceder` (bolsa) → `/garra/tiene_objeto` | `Bool` → `Bool` | `rutina_node` (29-nov): reproduce `rutinas/bag.yaml` + pose retraída | ✅ (ídem) |
| Base → todos | `/base/emergency_stop` | `Bool`, latched (`true` = detenido) | lo publica `base_driver_node`; `brazo_real_node` lo escucha (29-nov): con `true` para y rechaza movimientos | ✅ brazo (probado con el Arduino falso); HRI no lo escucha |
| Base/Nav → HRI | `/nav/pose`, `/nav/safety_state` | `PoseStamped`, `String` | en la ficha; no están en `milo_mapeo` | ❌ |
| Brazo ↔ Base | `/joint_states` | `sensor_msgs/JointState` | lo publican el driver de las ruedas y el del brazo, cada uno sus joints | ✅ (si hay un solo `robot_state_publisher`) |
| Todos | `/tf`, `/tf_static` | TF2 | ver §4 | ⚠️ |

La ficha de la líder (`contratos_externos.md`) pide otros nombres y mensajes propios para el
brazo (`/arm/gripper_state` con `GripperState.msg`, acciones `/arm/pick_object`,
`/arm/open_door`, ...): ver P18 en `docs/PENDIENTES.md`. Hoy el código de HRI usa `/garra/...`
con `String`/`Bool`, y el brazo sigue a ese código.

## 4. Árbol de coordenadas (TF)

```mermaid
flowchart TB
  map["map"] -- "AMCL o slam_toolbox (Jetson)" --> odom["odom"]
  odom -- "base_driver_node (Jetson)" --> bf["base_footprint"]
  bf -- "robot_state_publisher (URDF)" --> bl["base_link → columna → lift"]
  bl -- "robot_state_publisher con /joint_states del brazo" --> l6["link_1 … link_6"]
  l6 --> tcp["gripper_tcp"]
  l6 --> camf["gripper_camera_*_optical_frame"]
  bl --> laser["laser (mira hacia atrás)"]
```

Cada flecha tiene que tener **un solo** dueño. Hoy no es así: la navegación de la Jetson arranca
su propio `robot_state_publisher` con `lock_arm:=true` (el brazo pegado en la pose plegada) y
`brazo-pc` arranca otro con el brazo móvil. Con los dos en la misma red, los frames del brazo
salen de dos lados a la vez (en RViz el brazo salta entre la pose real y la plegada) y
`/robot_description` queda con el último que se publicó.

Si todo corre en el PC (`./robot.sh todo`, 29-nov-2026) esto ya está resuelto: queda **un solo**
`robot_state_publisher`, el del brazo (brazo móvil, lift fijo), y el del equipo no se lanza
(`MILO_SIN_RSP=1`). Probado sin hardware (puertos falsos y `arduino_falso`): un solo publicador de
`/tf_static` y `/robot_description`, dos de `/joint_states` (ruedas y brazo) y el TCP en la pose
de arranque (0,939; −0,090; 1,026 m).

## 5. Lo que falta para tener claras las comunicaciones

Ordenado por lo que más rompe:

1. **Una sola red de ROS.** HRI usa `ROS_DOMAIN_ID=12` por defecto, la Jetson y `./robot.sh` el
   7, y `./sim.sh` el 0. Con dominios distintos los nodos ni se ven. Acordar el 7 para todo el
   robot (HRI lo cambia con la variable al hacer `docker compose up`) y en qué red física está
   cada computador: el cable 10.43 o el WiFi de la Jetson 10.42 (FastDDS tiene que anunciarse en
   la interfaz correcta; la Jetson tiene un perfil `~/.ros/fastdds_usb.xml`).
2. **Un solo `robot_state_publisher`.** Uno, con `lock_arm:=false lift_fijo:=-0.047`, que junte el
   `/joint_states` de las ruedas y el del brazo. Acordar quién lo lanza (propuesta: la Jetson, con
   el URDF del brazo móvil) y quitarlo del otro lado. Con todo en el PC (`./robot.sh todo`) ya
   queda uno solo (ver §4).
3. **Nombre de la acción de navegación.** HRI llama `/nav/navigate_to_pose` y Nav2 la sirve en
   `/navigate_to_pose`: o HRI cambia su `topicos.yaml`, o Navegación remapea el `bt_navigator`.
   **Mientras tanto (29-nov):** `ros2 run andesrobot_navigation puente_nav` pasa las metas, el
   avance, el resultado y la cancelación de un nombre al otro; `./robot.sh todo navegar` lo
   lanza solo. Falta además que los **lugares** sean los del mapa real: el
   `casa_lugares.yaml` de HRI tiene las coordenadas de la casa SIMULADA; con el mapa del
   laboratorio hay que anotar de nuevo `indoor`, `sofa`, `living_room`, `refrigerator`,
   `cabinet`, `coffee_table`, `shelf` y `coat_rack` (los que usa su `nombres.yaml`).
4. **Visión sin contrato escrito.** Confirmar nombres, tipos y en qué computador corre. Pedir que
   la posición del objeto sea `geometry_msgs/PointStamped` (con frame y hora) en vez de `Point`:
   sin frame no se sabe si es respecto de la cámara, del robot o del mapa. Leído su repo
   (`Computer_Vision`, 15-nov): lo único con ROS es `Dataset/Code_Dataset/detect.py`, que abre
   su propia RealSense D435i y publica cada detección; no hay nada de personas (registro,
   «al frente», sofá). Y **los nombres de clase no calzan**: HRI espera exactamente
   `redbull_can`, `rubik_cube` y `cup` (su `nombres.yaml`), y el modelo de 9 clases dice
   `redbull` y `rubik` y no tiene `cup`; como el orquestador compara el texto exacto, ese
   aviso nunca le llega (sigue igual, con una advertencia, tras 30 s). Uno de los dos tiene que
   cambiar los nombres.
5. ~~**Seta del brazo cuando para la base.**~~ Hecho el 29-nov: `brazo_real_node` escucha
   `/base/emergency_stop` y con `true` manda X, corta la trayectoria y rechaza las nuevas
   (probado con el Arduino falso). Sigue faltando una seta FÍSICA cuando todo corre en el PC
   (el driver de las ruedas la lee por un pin de la Jetson).
6. ~~**Lo que el orquestador pide al brazo y no está**~~ (`/garra/entregar`/`/garra/entregado`
   y `/garra/proceder`): hecho el 29-nov en `rutina_node`. Faltan las RUTINAS grabadas con el
   brazo real, una por clase que pida HRI (`rutinas/redbull.yaml`, `bag.yaml`...,
   `entregar.yaml` y `retraida.yaml`). Queda decidir si se pasa a los nombres de la ficha (`/arm/...` con
   mensajes propios); si sí, hace falta un **paquete de interfaces común**
   (`andesrobot_interfaces` con los `.msg`/`.srv`/`.action`) en un solo repo que todos compilen.
7. **Calidad de servicio (QoS).** La base publica la seta "latched" (el que llega tarde igual
   recibe el último valor); HRI escucha todo con la QoS por defecto (sin latched), así que si
   arranca después de una parada no la ve. Para avisos de estado, acordar *transient local*.
8. **Reloj común.** TF y las imágenes llevan hora: si el reloj del PC y el de la Jetson difieren,
   las transformaciones entre máquinas fallan ("extrapolation into the future"). Sin medir:
   comparar con `date` en las dos y, si difieren, `chrony` con la Jetson como referencia.
9. **Tiempos máximos.** HRI espera 60 s a la garra y 120 s a la navegación; anotarlos en el
   contrato para que cada equipo sepa cuánto puede tardar.
10. **Estado de cada equipo.** Solo HRI publica en qué está (`/orquestador/estado`). Un tópico de
    estado por equipo (`/nav/safety_state` está en la ficha; para el brazo, `/arm/gripper_state`)
    ayuda a saber quién se trabó.
11. **Un dueño por puerto y por dispositivo.** El Arduino del brazo lo usa o el control de Xbox o
    `brazo_real_node`, nunca los dos; la cámara de la pinza no debería viajar por la red (30 Hz de
    imágenes): que la procese el computador donde está enchufada y publique solo resultados.
12. **Quién lanza qué y en qué orden.** Un comando por computador y una lista de arranque
    (Jetson: base + lidar + navegación + `robot_state_publisher`; PC: brazo; HRI: orquestador al
    final, cuando los demás contestan).
    Con todo en el PC, Milo es un comando: `./robot.sh todo [navegar [mapa]]`; HRI al final.

## 6. Prueba entre grupos sin el robot

```bash
bash ros2_ws/src/andesrobot_arm/scripts/prueba_orquestador.sh
```

Baja el repo de HRI (a `~/milo_equipos/`, fuera de este repo), compila su orquestador dentro del
contenedor (en `/tmp`) y corre **el reto entero** con el orquestador de verdad contra el brazo
de este repo (`rutina_node` + `brazo_real_node` + Arduino falso). La voz y los modelos de HRI se
reemplazan por respuestas fijas (`scripts/hri_falso.py`); Navegación y Visión, por el simulador
de HRI (su navegación con el nombre del Nav2 real, para que pase por `puente_nav`). Tarda ~2 min
y termina con una línea OK/FALLO por pedido. El 29-nov-2026, con HRI en su commit `e4284fa`:
reto completo, 2 agarres, 2 entregas, la bolsa y 8 de 8 metas de navegación por el puente,
todo OK. No prueba: la Visión real, el Nav2 real, la red entre computadores ni el brazo real.

### Con la integración de Visión de Piero (1-dic-2026)

Piero (Visión) publicó `github.com/pierogiomar070707/Computer_Vision-Piero`: Visión como nodos de
ROS (`robocup_vision`: cámara, registro de caras, búsqueda de objetos y un puente a los tópicos
de HRI), una **copia de HRI con cambios** y pruebas del reto con Gazebo, por texto o por voz.

```bash
bash pruebas/prueba_con_piero.sh
```

corre su prueba por texto («Parte 1») con NUESTRA rama, sin ventanas, en el dominio 73, con su
orquestador y **nuestro brazo** en lugar de su garra simulada. Resultado del 1-dic-2026 (repo de
Piero en `ab559dc`): **2/2 entregas, presentación, «bolsa recibida» y «reto terminado»**; el
brazo contestó `agarrar "cup"`, `"bowl"` y `"bag"` y las dos entregas, y la garra de su
simulador no habló ni una vez. La Visión fue la de su simulador; su Visión real se probó aparte:
arranca con la webcam del portátil, publica la imagen y responde sus 9 clases (no se mostró
ninguna cara ni objeto: no había nadie frente a la cámara).

Diferencias de su versión respecto del HRI original, que importan al brazo:

| Qué | HRI original | Copia de Piero |
|---|---|---|
| Acción de navegación | `/nav/navigate_to_pose` (hace falta `puente_nav`) | `/navigate_to_pose` directo |
| Nombre del Red Bull que manda a la garra | `redbull_can` | `redbull` (como el modelo): rutina `redbull.yaml` |
| Si la garra falla | avisa y sigue | **detiene el reto** («reto detenido: Garra no confirmo...») |
| Buscar objeto / persona | espera la respuesta de Visión | Milo gira en el lugar (`/spin`, `/spin_persona`) hasta que Visión confirma |
| Dominio de ROS | 12 | 73 |
| Su simulador | simula Navegación, Visión y Garra | Navegación y Visión se pueden apagar; la **garra siempre** (con el brazo real no hay que lanzarlo, o desviar su garra como hace `prueba_con_piero.sh`) |

Otras notas: su Visión usa un modelo de objetos anterior al nuestro (el del 26-nov, «entrega1
v02»; nosotros el del 28-nov, «v05»), con las mismas 9 clases; su instalador usa una copia de
nuestro repo fija en un commit del 5-nov (la prueba de arriba muestra que la rama `integracion`
también le sirve); y su repo trae restos que no deberían ir (`.bak`, `__pycache__`).

## 7. Cómo revisarlo con el robot prendido

```bash
ros2 node list                          # ¿están todos los nodos de todos los equipos?
ros2 topic info -v /garra/tiene_objeto  # quién publica, quién escucha y con qué QoS
ros2 action list                        # ¿existe /navigate_to_pose o /nav/navigate_to_pose?
ros2 run tf2_tools view_frames          # árbol de TF en un PDF: cada frame con un solo dueño
ros2 topic echo /robot_description --once | head -5   # ¿lock_arm o brazo móvil?
rqt_graph                               # el dibujo de nodos y tópicos en vivo
```

Todo con el mismo `ROS_DOMAIN_ID` en la terminal (`export ROS_DOMAIN_ID=7`).
