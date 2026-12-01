*milo_ws · ROS 2 Humble · Gazebo Classic 11 · Docker*

# Milo: el brazo y su workspace

Informe técnico de `milo_ws` centrado en el brazo de Milo: su modelo, su hardware real, la cinemática, el control en Gazebo y la cámara de la pinza. También explica cómo se ejecuta el workspace (Docker y scripts) y resume, como contexto, la base móvil, que desarrolla otro equipo. Todos los valores están tomados del código y de pruebas corridas sobre él.

**Fecha:** 23 de octubre de 2026 · **Alcance:** los 9 paquetes de `ros2_ws/src`, Docker y los scripts · **Rama:** `brazo` (base: `72fc3a1 Workspace de Milo`)

| Dato | Qué es |
| ---: | --- |
| **6 + 1** | ejes en la cinemática inversa: 6 del brazo + el lift |
| **0 – 2.43 m** | alturas del TCP con brazo + lift; 0.97 m de alcance al frente |
| **8.05 kg** | brazo con motores y pinza en ABS (4.42 kg en el CAD original) |
| **4 canales** | de la cámara de la pinza: color, profundidad, nube de puntos e infrarrojo |

## Contenido

**Para empezar**

- [Antes de empezar: qué es y cómo leerlo](#intro)
- [Glosario](#glosario)

**I · El proyecto**

1. [Qué es Milo y qué hay aquí](#alcance)
2. [Docker y scripts](#docker)
3. [Paquetes y flujo de datos](#arquitectura)

**II · El brazo**

4. [Modelo del robot y medidas](#modelo)
5. [Cadena cinemática](#cadena)
6. [Hardware real y masas del brazo](#hardware)
7. [Cinemática directa](#fk)
8. [Punto de agarre (TCP)](#tcp)
9. [Jacobiano](#jacobiano)
10. [Cinemática inversa](#ik)

**II · El brazo (cont.)**

11. [Inclusión del lift (7 ejes)](#lift)
12. [Espacio de trabajo y rango con el lift](#workspace)
13. [El brazo en simulación](#brazo-sim)
14. [Cámara de profundidad en la pinza](#camara)
15. [Dónde se usan estos métodos hoy](#aplicaciones)

**III · Base móvil**

16. [Simulación en Gazebo](#gazebo)
17. [Masas y estabilidad de la base](#masas-base)
18. [Milo físico](#fisico)
19. [Filtro de seguridad](#seguridad)
20. [Mapeo (SLAM)](#slam)

**IV · Estado**

21. [Validación](#validacion)
22. [Problemas y soluciones](#problemas)
23. [Pendientes](#pendientes)
24. [Cómo usarlo](#uso)

<a id="intro"></a>

## Antes de empezar: qué es y cómo leerlo

> **En palabras simples:** Milo es un robot con ruedas que lleva un brazo mecánico. Este informe trata sobre todo del **brazo**: cómo se describe en el computador, cómo se calcula hacia dónde mover cada motor para que la pinza llegue a un punto, y cómo se prueba todo en un simulador antes de usar el robot real.

### Qué se está haciendo

Para que un brazo robótico tome un objeto, alguien tiene que decirle cuánto girar cada uno de sus motores. Una persona piensa «quiero la mano ahí» y su cerebro resuelve el resto; el robot necesita hacer esa cuenta. Este equipo construyó tres cosas:

1. **Un modelo digital del robot** (el «gemelo virtual»): las medidas, masas y uniones de cada pieza, sacadas del diseño 3D y corregidas con los datos del fabricante. Secciones 4 a 6.
2. **Las matemáticas del movimiento** (la cinemática): pasar de ángulos de motores a la posición de la pinza, y al revés. Secciones 7 a 12.
3. **La simulación**: el robot completo en un mundo virtual con física, donde se le puede pedir «lleva la pinza aquí» y se mueve, con una cámara en la pinza que ve igual que la real. Secciones 13 y 14.

### Por qué así

- **Simular primero:** el brazo real todavía no tiene software de control, y un error en el robot real puede romper piezas o golpear a alguien. En el simulador los errores son gratis.
- **Un solo modelo para todo:** las cuentas, la simulación y las figuras leen el mismo archivo de descripción del robot (el URDF). Si se corrige una medida, todo se actualiza solo.
- **Mismos nombres que el robot real:** los programas usan los mismos canales de datos en la simulación y en el robot, así lo probado en el simulador sirve después sin reescribirlo.

### Cómo leer este informe

- Cada sección empieza con un recuadro **«En palabras simples»** que dice qué es y para qué sirve. Si solo se lee eso, se entiende el proyecto.
- La [figura A](#fig-articulaciones), un poco más abajo, dibuja una articulación de cada tipo con todos los símbolos de las fórmulas.
- Cada fórmula viene seguida de **«Se lee así»**: qué significa cada símbolo, en palabras, y un ejemplo con números de Milo.
- Los términos técnicos están en el [glosario](#glosario), justo abajo.
- Las tablas y el texto en letra de código (por ejemplo `joint_2`) son nombres exactos en los archivos del proyecto; sirven para buscarlos, no hace falta entenderlos para seguir la idea.

### Notación de las fórmulas

<a id="fig-articulaciones"></a>

![Dos paneles con el robot real visto desde una esquina, con las mallas 3D casi transparentes y encima el esqueleto de eslabones (líneas) y articulaciones (círculos). Izquierda, joint_2: la base del brazo en gris, el brazo que gira en azul, el eje z_i naranja saliendo del hombro, el ángulo q_i entre el esqueleto punteado con q_i = 0 y el actual, la palanca punteada de p_i a la pinza p_e y la flecha negra J_v,i. Derecha, el lift: base y columna en gris, carro y brazo en azul subidos una distancia q_i = d respecto al esqueleto punteado, el eje z_i vertical y la flecha negra J_v,i hacia arriba en la pinza.](../../ros2_ws/src/andesrobot_arm/docs/figuras/fig_articulaciones.png)

**Figura A.** Las dos clases de articulación de Milo y los símbolos que usan las fórmulas. Izquierda: rotativa (R), joint_2 (el hombro). Derecha: prismática (P), el lift. Las piezas son las mallas reales del URDF, casi transparentes y vistas desde una esquina; encima va el esqueleto que usan las cuentas: una línea por eslabón y un círculo por articulación. Gris: lo que no se mueve con esa articulación; azul: lo que mueve. Postura de ejemplo: joint_2 = 0.6, joint_3 = 1.1 y joint_5 = 0.6 rad; en el panel P, el lift subió 0.30 m.

**Cómo leer la figura**, de abajo hacia arriba, como se recorre la cadena:

| Símbolo | En la figura | Qué es | Rotativa (R) | Prismática (P) |
| --- | --- | --- | --- | --- |
| $`\{i-1\}`$ | ejes x, y, z en link_1 (R) o al pie de la columna (P) | frame de la pieza anterior: desde ahí se mide todo lo de esta articulación | igual en las dos |  |
| $`T_{o,i}`$ | flecha morada punteada | dónde está montado el motor sobre la pieza anterior: traslación + giro **fijos**, del `<origin xyz rpy>` del URDF | igual en las dos; no cambia nunca |  |
| $`\mathbf p_i`$ | punto negro | posición del motor $`i`$ | igual en las dos |  |
| $`\mathbf z_i`$ (y $`\mathbf k_i`$) | flecha naranja gruesa | el eje de la articulación. $`\mathbf k_i`$ es ese eje escrito en el frame de la pieza (el `<axis>` del URDF); $`\mathbf z_i`$ es el mismo eje visto desde la base | eje **de giro** (en joint_2, horizontal) | eje **de avance** (en el lift, vertical) |
| $`q_i`$ | arco o cota naranja | la variable de la articulación: lo único que el motor cambia | **ángulo**, en rad | **distancia** $`d`$, en m |
| $`q_i = 0`$ | esqueleto punteado azul | posición de referencia, la del URDF sin mover esa articulación | el mismo brazo con joint_2 en 0 | el brazo entero 0.30 m más abajo, con el carro en su posición media |
| $`M_i(q_i)`$ | recuadro de abajo | el movimiento que agrega la articulación según $`q_i`$ | girar $`q_i`$ alrededor de $`\mathbf z_i`$ | avanzar $`q_i`$ a lo largo de $`\mathbf z_i`$ |
| $`\{i\}`$ | (no se dibuja: sale de $`\mathbf p_i`$ y se mueve con la pieza azul) | frame de la pieza siguiente, después del movimiento: el $`\{i-1\}`$ de la próxima articulación | girado $`q_i`$ | trasladado $`q_i`$, mismos ejes |
| $`\mathbf p_e`$ | punto naranja | la pinza (el TCP, *e* de efector) | igual en las dos |  |
| $`\mathbf p_e - \mathbf p_i`$ | línea negra punteada (panel R) | la «palanca»: flecha del motor a la pinza | importa: más larga, más se mueve la pinza | no importa |
| $`J_{v,i}`$ | flecha negra en la pinza | velocidad de la pinza si solo esta articulación se mueve a 1 rad/s o 1 m/s: la columna $`i`$ del jacobiano (sección 9) | $`\mathbf z_i \times (\mathbf p_e - \mathbf p_i)`$: de lado, tangente al círculo | $`\mathbf z_i`$: paralela al eje |
| $`J_{\omega,i}`$ | (no se dibuja) | cuánto gira la pinza por esta articulación | $`\mathbf z_i`$: gira igual que el motor | $`\mathbf 0`$: no gira |

Toda la cadena de Milo es esto repetido: 7 veces una de estas dos figuras (el lift es P, joint_1 a joint_6 son R), cada una montada sobre la anterior, más las uniones fijas, que solo tienen $`T_{o,i}`$. La lista de las 7 variables es $`\mathbf q = (q_1, \ldots, q_7)`$, en el orden lift, joint_1, …, joint_6. La cinemática directa (sección 7) multiplica los $`T_{o,i}\,M_i(q_i)`$ de la base a la pinza; el jacobiano (sección 9) junta las 7 columnas $`J_{v,i}`$, $`J_{\omega,i}`$.

Más símbolos que aparecen en las fórmulas:

| Se escribe | Significa | Ejemplo |
| --- | --- | --- |
| $`\mathbf q`$ | lista con la posición de cada motor (7 números) | $`\mathbf q = (0,\ 0,\ 0.35,\ 0.9,\ 0,\ 0.6,\ 0)`$: lift en 0 y ángulos en radianes |
| $`q_i`$ | el número $`i`$ de esa lista | $`q_3 = 0.9`$ rad ≈ 52° |
| letra en negrita: $`\mathbf p`$, $`\mathbf e`$ | un vector: una flecha o una lista de números | posición $`\mathbf p = (x, y, z)`$ en metros |
| letra mayúscula: $`T`$, $`R`$, $`J`$ | una matriz: tabla de números que transforma vectores | $`R`$: 3×3, una orientación |
| $`{}^{b}T_{e}`$ | pose de $`e`$ (la pinza) vista desde $`b`$ (la base) | dónde está y hacia dónde apunta la pinza, medido desde el suelo bajo el robot |
| $`\Delta`$ | «un cambio pequeño de» | $`\Delta\mathbf q`$: cuánto mover cada motor en un paso |
| $`\lVert\mathbf v\rVert`$ | largo de un vector | $`\lVert(3, 4, 0)\rVert = 5`$ |
| $`\mathbf a \times \mathbf b`$ | producto cruz: vector perpendicular a los dos | girar alrededor de Z un punto que está en X lo mueve en Y |
| $`R^\top`$ | transpuesta: la matriz «dada vuelta»; en rotaciones, el giro contrario |  |
| $`\prod`$, $`\sum`$ | multiplicar (o sumar) todos los términos de una lista | $`\prod_{i=1}^{3} a_i = a_1 a_2 a_3`$ |
| $`\pi`$, rad | ángulos en radianes: $`\pi`$ rad = 180° | 0.5 rad ≈ 28.6° |

<a id="glosario"></a>

## Glosario

Ordenado de lo general a lo específico. La última columna dice dónde aparece en Milo.

| Término | Qué significa | En Milo |
| --- | --- | --- |
| <a id="g-robot-manipulador-movil"></a>Robot manipulador móvil | Robot que combina una base con ruedas (se desplaza) y un brazo (manipula objetos). | Milo: base de hoverboard + columna con lift + brazo de 6 ejes + pinza. |
| <a id="g-brazo-robotico"></a>Brazo robótico | Cadena de piezas rígidas unidas por motores, como un brazo humano: hombro, codo, muñeca. | EB300 de Toolbox Robotics, 6 motores paso a paso. |
| <a id="g-articulacion"></a>Articulación | Unión entre dos piezas que permite movimiento; en inglés *joint*. Cada una tiene un motor. | `joint_1` … `joint_6` y `vertical_lift_joint`. |
| <a id="g-eslabon"></a>Eslabón | Pieza rígida entre dos articulaciones; en inglés *link*. | `link_2_1` es el «brazo superior». |
| <a id="g-rotativa"></a>Rotativa | Articulación que gira, como una bisagra o el codo. Se mide en radianes. | joint_1 … joint_6. |
| <a id="g-prismatica"></a>Prismática | Articulación que desliza en línea recta, como un cajón. Se mide en metros. | El lift: sube y baja 1 m por la columna. |
| <a id="g-grado-de-libertad"></a>Grado de libertad | Cada movimiento independiente que el robot puede hacer. También «eje» o DOF (*degree of freedom*). | 6 del brazo + 1 del lift = 7. |
| <a id="g-lift"></a>Lift | Elevador: carro que sube y baja por la columna llevando el brazo. | De −0.4 a +0.6 m respecto a su posición media. |
| <a id="g-pinza"></a>Pinza | Herramienta de dos dedos al final del brazo; en inglés *gripper*. | EBG-20, abre de 3 a 49 mm. |
| <a id="g-tcp"></a>TCP | *Tool Center Point*: el punto de la herramienta que se quiere llevar a un lugar. Es «la punta» que controla el robot. | Entre los dedos de la pinza, 10.2 cm delante de la muñeca. |
| <a id="g-frame"></a>Frame | Sistema de coordenadas (origen + ejes X, Y, Z) pegado a una pieza; también «marco de referencia». Las posiciones siempre se dan respecto a un frame. | `base_footprint`: en el suelo bajo las ruedas, X adelante, Y a la izquierda, Z arriba. |
| <a id="g-pose"></a>Pose | Posición (dónde está, x, y, z) + orientación (hacia dónde apunta) de algo. | «Pinza en (0.7, 0, 0.6) m apuntando hacia abajo». |
| <a id="g-roll-pitch-yaw"></a>Roll, pitch, yaw | Tres giros que describen una orientación: alrededor de X (alabeo), de Y (cabeceo) y de Z (guiñada), como en un avión. | yaw = 90° es mirar hacia la izquierda. |
| <a id="g-radian"></a>Radián | Unidad de ángulo: 1 rad ≈ 57.3°, π rad = 180°, 2π rad = una vuelta. | Límites provisorios de ±π = ±180°. |
| <a id="g-matriz-de-rotacion"></a>Matriz de rotación | Tabla de 3×3 números que describe una orientación. Multiplicada por un vector, lo gira. | La orientación del TCP. |
| <a id="g-transformacion-homogenea"></a>Transformación homogénea | Tabla de 4×4 que junta una rotación (3×3) y una traslación (3 números). Encadenar dos transformaciones es multiplicar sus matrices. | Cada articulación aporta una; su producto da la pose de la pinza. |
| <a id="g-cuaternion"></a>Cuaternión | Otra forma de escribir una orientación con 4 números (x, y, z, w). ROS la usa en sus mensajes porque no tiene casos raros. | Pinza sin girar = (0, 0, 0, 1). |
| <a id="g-cinematica"></a>Cinemática | Estudio del movimiento sin mirar las fuerzas: solo geometría (ángulos, posiciones, velocidades). |  |
| <a id="g-cinematica-directa"></a>Cinemática directa | Dados los ángulos de los motores, calcular dónde queda la pinza. Siempre tiene una única respuesta. En inglés FK (*forward kinematics*). | Sección 7. |
| <a id="g-cinematica-inversa"></a>Cinemática inversa | Lo contrario: dada la pose a la que se quiere llevar la pinza, encontrar los ángulos. Puede tener varias soluciones o ninguna. En inglés IK. | Sección 10; la usa el robot cada vez que se le pide ir a un punto. |
| <a id="g-jacobiano"></a>Jacobiano | Tabla que dice cuánto y hacia dónde se mueve la pinza cuando cada motor se mueve un poquito. Es la «sensibilidad» de la pinza a cada motor. | Matriz de 6×7 (sección 9). |
| <a id="g-singularidad"></a>Singularidad | Postura en que el brazo pierde la capacidad de moverse en alguna dirección (por ejemplo, totalmente estirado). Cerca de ella, pedir ese movimiento exige giros enormes. | La IK usa amortiguamiento (λ) para no descontrolarse ahí. |
| <a id="g-iteracion"></a>Iteración | Repetir un cálculo pequeño muchas veces, acercándose un poco cada vez a la respuesta. «Converger» es llegar lo bastante cerca. | La IK hace hasta 200 iteraciones por intento. |
| <a id="g-minimo-local"></a>Mínimo local | Situación en que un método iterativo se queda atascado: ningún paso pequeño mejora, pero la respuesta no es buena. | Por eso la IK reintenta desde posturas al azar. |
| <a id="g-redundancia"></a>Redundancia | Tener más articulaciones de las necesarias: hay infinitas formas de llegar al mismo punto y hay que elegir una. | 7 ejes para 6 números de una pose. |
| <a id="g-espacio-de-trabajo"></a>Espacio de trabajo | Conjunto de todos los puntos a los que puede llegar la pinza. | Del suelo a 2.46 m de alto, 0.97 m al frente (sección 12). |
| <a id="g-denavit-hartenberg"></a>Denavit-Hartenberg | Convención clásica para describir un brazo con 4 números por articulación (DH). Aquí no se usa: se lee el URDF directo. | El fabricante publica una tabla DH del EB300 (sección 5). |
| <a id="g-urdf"></a>URDF | *Unified Robot Description Format*: archivo de texto (XML) que describe las piezas del robot, cómo se unen, sus masas y sus mallas 3D. | `andesrobot.urdf.xacro`. |
| <a id="g-xacro"></a>xacro | URDF con variables y macros, para no repetir código. Se «procesa» para obtener el URDF final. | `lock_arm:=false` es un argumento del xacro. |
| <a id="g-malla"></a>Malla | Modelo 3D de una pieza (archivo STL), exportado del CAD. Se usa para dibujar y para choques. | Exportadas de Fusion 360. |
| <a id="g-cad"></a>CAD | Programa de diseño 3D (aquí Fusion 360) donde se dibujó el robot. |  |
| <a id="g-centro-de-masa"></a>Centro de masa | Punto donde se puede considerar concentrado todo el peso de una pieza. La inercia dice cuánto le cuesta empezar a girar. | Los da el CAD para cada pieza. |
| <a id="g-torque"></a>Torque | Fuerza de giro (fuerza × distancia al eje), en N·m. Lo que tiene que dar un motor para mover el brazo. | NEMA23: 2.4 N·m. |
| <a id="g-motor-paso-a-paso"></a>Motor paso a paso | Motor que gira en pasos fijos, muy preciso sin sensor; en inglés *stepper*. El reductor es un engranaje que lo hace más lento y con más fuerza. | Los 6 del EB300 (NEMA23 y NEMA17). |
| <a id="g-ros-2"></a>ROS 2 | *Robot Operating System*: conjunto de programas y reglas para que las partes de un robot se comuniquen. Versión usada: Humble. | Todo el software de Milo. |
| <a id="g-nodo"></a>Nodo | Un programa de ROS que hace una tarea. | `arm_ik_node` calcula la cinemática inversa. |
| <a id="g-topic"></a>Topic | Canal con nombre por donde los nodos se mandan mensajes (como un grupo de chat). | `/arm/target_pose`: «lleva la pinza aquí». |
| <a id="g-tf"></a>TF | Sistema de ROS que guarda dónde está cada frame respecto a los demás, en cada instante. | De `base_footprint` a `gripper_tcp`. |
| <a id="g-launch"></a>Launch | Archivo que arranca varios nodos a la vez con su configuración. | `arm_sim.launch.py`. |
| <a id="g-controlador"></a>Controlador | Programa que lleva los motores a los valores pedidos y avisa si lo logró. | `arm_controller`: lift + joint_1…6. |
| <a id="g-ros2-control"></a>ros2_control | Parte de ROS que separa el controlador del hardware: el mismo controlador sirve para el robot real o el simulado. |  |
| <a id="g-trayectoria"></a>Trayectoria | Lista de posiciones de los motores en el tiempo, de la postura actual a la nueva. | La genera el nodo de IK. |
| <a id="g-tolerancia-de-meta"></a>Tolerancia de meta | Cuánto puede quedar lejos del objetivo una articulación para dar el movimiento por bueno. | 0.02 rad (≈ 1.1°) y 5 mm en el lift. |
| <a id="g-gazebo"></a>Gazebo | Simulador de robots: reproduce física, gravedad, choques y sensores. Permite probar sin el robot real. | Gazebo Classic 11. |
| <a id="g-rviz"></a>RViz | Visualizador de ROS: muestra el robot, sus frames, sensores y marcadores. No simula física. | Ahí se arrastra la esfera para mover el brazo. |
| <a id="g-marcador-interactivo"></a>Marcador interactivo | Objeto que se arrastra con el mouse en RViz; al soltarlo publica una pose. | La esfera naranja de la pinza. |
| <a id="g-docker"></a>Docker | Herramienta que empaqueta un sistema completo (Ubuntu + ROS + programas) en una «imagen». Un contenedor es esa imagen corriendo. Así todos los PCs tienen el mismo entorno. | Imagen `milo:humble`, contenedor `milo`. |
| <a id="g-git"></a>Git | Programa que guarda el historial de cambios del código. Un commit es un cambio guardado; una rama, una línea de trabajo paralela. | Rama `brazo` en GitHub. |
| <a id="g-camara-de-profundidad"></a>Cámara de profundidad | Cámara que además de la imagen mide la distancia a cada punto. Esta lo hace con luz estructurada: proyecta puntos infrarrojos y mira cómo se deforman. | Orbbec Gemini Plus, en la pinza. |
| <a id="g-nube-de-puntos"></a>Nube de puntos | Conjunto de puntos 3D (x, y, z, a veces color) que la cámara de profundidad mide en la escena. | `/gripper_camera/depth/points`. |
| <a id="g-infrarrojo"></a>Infrarrojo | Luz invisible al ojo humano (IR). La cámara la usa para medir profundidad incluso a oscuras. |  |
| <a id="g-fov"></a>FOV | *Field of view*: ángulo que abarca una cámara. | Profundidad: 67.9° × 45.3°. |
| <a id="g-disparidad"></a>Disparidad | Cuánto se corre un mismo punto entre dos imágenes tomadas desde lugares distintos. Mientras más cerca está el objeto, más se corre (como al mirar un dedo con un ojo y luego con el otro). |  |
| <a id="g-lidar"></a>Lidar | Sensor que gira y mide distancias con un láser en todas direcciones (un «radar de luz»). | RPLIDAR C1 de la base. |
| <a id="g-slam"></a>SLAM | *Simultaneous Localization and Mapping*: el robot arma un mapa mientras se ubica en él. | slam_toolbox (base, otro equipo). |
| <a id="g-odometria"></a>Odometría | Estimar cuánto se movió el robot contando las vueltas de las ruedas. | `/odom`. |
| <a id="g-monte-carlo"></a>Monte Carlo | Método que prueba miles de casos al azar y mira los resultados, en vez de calcular la respuesta exacta. | Así se dibujó el espacio de trabajo. |
| <a id="g-yolo"></a>YOLO | *You Only Look Once*: familia de redes neuronales que, en una sola pasada por la foto, dicen qué objetos hay y dónde. La librería Ultralytics las trae ya entrenadas. | Detector de la manija (sección 14). |
| <a id="g-dataset"></a>Dataset y etiqueta | Conjunto de fotos con la respuesta correcta anotada (la etiqueta: dónde está el objeto). La red aprende comparando lo que predice con la etiqueta. | Las fotos de la manija; las etiqueta el simulador. |
| <a id="g-keypoint"></a>Keypoint | Punto con nombre que la red aprende a ubicar en la foto, como las articulaciones de una persona en un detector de poses. | Eje, agarre y punta de la manija. |
| <a id="g-afinar"></a>Afinar (*fine-tuning*) | Partir de una red ya entrenada con muchas fotos y enseñarle solo lo nuevo. Necesita cientos de fotos y minutos, no millones y días. | `yolov8s-pose` afinado para la manija. |
| <a id="g-domain-randomization"></a>Variación al azar (*domain randomization*) | Cambiar al azar colores, luces y formas en el simulador, para que la red aprenda la forma del objeto y no los detalles de una escena. | Variantes de la puerta cada 5 fotos. |
| <a id="g-map"></a>mAP50 | Medida de qué tan bien detecta una red: 1.0 significa que encontró todos los objetos sin falsas alarmas (contando como acierto una caja que coincide al menos en 50 %). | 0.995 para la manija. |
| <a id="g-pca"></a>PCA (análisis de componentes principales) | Dada una nube de puntos, encuentra la dirección en que están más repartidos: en un objeto alargado, su eje largo. | Orientar los dedos para agarrar un objeto de la mesa (sección 13). |
| <a id="g-control-visual"></a>Control visual (*visual servoing*) | Mover el robot corrigiendo con lo que ve la cámara en cada instante, en vez de calcular un destino una vez y moverse a ciegas. | Plan para los últimos centímetros hasta la manija. |

# Parte I · El proyecto

*Qué es Milo, cómo está organizado el workspace y cómo se ejecuta.*

<a id="alcance"></a>

## 1. Qué es Milo y qué hay aquí

> **En palabras simples:** Qué es Milo, qué partes tiene y qué ya funciona. Hoy todo el brazo funciona en simulación; en el robot real solo se mueve la base.

Milo (`andesrobot`) es un manipulador móvil: una base diferencial con ruedas y electrónica de hoverboard, un RPLIDAR C1, una IMU, una columna vertical con un carro que sube y baja (el *lift*), un brazo de 6 articulaciones rotativas y una pinza de dos dedos.

`milo_ws` es el workspace del equipo. Contiene todo lo necesario para dos modos de trabajo con los mismos topics: **simulación** en Gazebo (en cualquier PC) y **robot físico** (en el portátil que va sobre Milo). Lo que funciona hoy:

- **Base:** teleoperación con teclado, filtro de seguridad que frena ante obstáculos y mapeo 2D con slam_toolbox. En simulación y en el robot real.
- **Brazo:** cinemática directa e inversa (con el lift), control de brazo, lift y pinza en Gazebo, planificación sin choques con **MoveIt 2** (desde el 18 de octubre) y un marcador en RViz para moverlo con el mouse. **Solo en simulación**: aún no hay driver del brazo real.
- **Desafío de la puerta** (en curso): una puerta de prueba en Gazebo que se abre empujando, y un detector de la manija (YOLO) entrenado con imágenes simuladas que se etiquetan solas ([sección 14](#manija)). Falta probarlo con una puerta real y hacer el movimiento de abrir.

La documentación del repositorio está en español y pensada para estudiantes: cada launch, xacro, YAML y script explica sus conceptos en comentarios. El `README.md` es un paso a paso; los detalles por paquete están en `andesrobot_description/docs/ROBOT.md` y `andesrobot_arm/docs/BRAZO.md`.

### Estado del repositorio

| Commit / cambio | Contenido |
| --- | --- |
| `72fc3a1` | Workspace de Milo: base, Gazebo, seguridad, SLAM, driver del hoverboard, Docker |
| `0fbd9af` | Brazo: cinemática inversa con lift, control en Gazebo y marcador en RViz |
| `13cab44` | Documentación del brazo: CLAUDE.md, figuras y medidas generadas del URDF |
| `acce081` | Figura de la cadena con el lift: desplazamiento de cada tramo y rango del elevador |
| `653215a` | Índice del hardware real (EB300, EBG-20, motores, Gemini Plus); los documentos de terceros quedan fuera de git |
| `92805c5 · 5a79704` | Copia local de este informe (hoy en `docs/informe/`) y vista de RViz del brazo |
| `6e52d7d` | Masas reales del brazo (sección 6) y cámara de la pinza (sección 14) |
| `e578acc` | Estructura del repo: `docs/` en la raíz (informe y documentación del hardware) y drivers externos en `docker/milo.repos` |
| `7261aa5` | Tolerancias de meta del brazo y correcciones de la auditoría |
| `72944fb` · `6a0f32f` | El informe pasa a Markdown (`docs/informe/README.md`) para leerlo directo en GitHub; se quita la escena web |
| `cd672be` · `ad2908e` | Explicaciones para otras áreas, glosario, figura A (articulaciones R y P sobre el modelo 3D) y límite de la cámara de profundidad |
| `2619d5b` | Repasos de literatura (`docs/literatura/`) y de tecnologías (`docs/tecnologias/`, con diagramas de lazo cerrado y análisis de NBV) |
| `bb67df7` | Revisión completa del proyecto: 5 pruebas unitarias nuevas, prueba de humo en Gazebo, mesa de prueba anclada al mundo, figura B del lazo cerrado; validación repetida en Gazebo (sección 21) |
| `3015097` | **MoveIt 2 integrado**: paquete `andesrobot_moveit_config`, nodo `arm_moveit_node`, `arm_sim` planifica sin choques por defecto (`moveit:=true`), mesa y OctoMap de la cámara en la escena; figura C pasa de propuesta a lo que corre |
| `a2206b2` | Se integra `main` (casa RoboCup@Home, Nav2, informe de navegación del otro equipo) y se limpia la rama: el informe enlaza las figuras de `andesrobot_arm/docs/figuras/` en vez de guardar copias |
| `d781403` | Puerta de prueba para el desafío de abrir una puerta (`puerta:=true`): se abre empujando, manija de palanca, resortes, ángulos reales en `/puerta/joint_states` |
| `24b4c82` | YOLO (Ultralytics) en la imagen de Docker; los detectores ya entrenados no reconocen la manija simulada; generador de imágenes etiquetadas |
| `44ee336` | Variantes al azar de la puerta (colores, luz, medidas, ángulos) y script para entrenar el detector |
| `45ef778` | Protecciones del generador contra el resbalón de la base, primer detector de la manija entrenado (sección 14) y revisión de la documentación |
| `8e521f4` | Informe al día con la rama (fecha, paquetes, comando del brazo) |
| *23-oct* | Sección 15: ideas de método de una investigación paralela (percepción activa con otro brazo) que también sirven al brazo de Milo; figuras de la actualización (`fig_actualizacion.py`) |
| *8-nov* | `andesrobot_description` reemplazado por el modelo del equipo de estructura (estructura V-slot, cabeza, masas reales, brazo 3 cm más bajo); SRDF, figuras y masas al día (secciones 4–6, 13 y 17) |
| *9-nov* | Modelo de objetos nuevo del equipo (`dataset_reglamento3`): 9 de 26 objetos en la simulación; freno de ruedas a 100 N·m en `arm_sim` (con el robot rev. 1 la base avanzaba sola); `scripts/prueba_objetos.sh`, prueba para correr con el equipo (secciones 13 y 21) |

La rama está en GitHub: `github.com/Ivan1721/milo_ws`, rama `brazo` (repositorio público; el remoto usa SSH). En la raíz, `docs/` guarda lo que no es código: `docs/informe/`, este informe, y `docs/hardware/`, los manuales y modelos de las piezas (de terceros: solo su índice va a git). `ros2_ws/src/` queda solo para paquetes de ROS.

<a id="docker"></a>

## 2. Docker y scripts

> **En palabras simples:** Para que el software funcione igual en cualquier computador, todo se instala dentro de una «caja» llamada contenedor ([Docker](#g-docker)). Dos programas cortos, `sim.sh` y `robot.sh`, la abren y arrancan todo con un solo comando. Esta sección es para quien vaya a ejecutar el proyecto.

Todo corre dentro de un contenedor para que cualquier PC con Docker tenga el mismo entorno. La carpeta `ros2_ws/` del PC se monta en el contenedor como `/ros2_ws`: el código se edita en el PC y se compila y ejecuta adentro. Lo compilado (`install/`) y los mapas quedan en el PC aunque el contenedor se borre.

### Imagen `milo:humble`

- Base `osrf/ros:humble-desktop` + Gazebo ROS, xacro, RViz, slam_toolbox, nav2_map_server, laser_filters, teleop_twist_keyboard, ros2_control, ros2_controllers, gazebo_ros2_control y, desde el 18 de octubre, MoveIt 2 (`moveit`, `moveit-ros-perception` para el OctoMap y `moveit-setup-assistant`).
- Driver del lidar `sllidar_ros2` de Slamtec, compilado en `/opt/milo_drivers`. Su versión (commit `3430009`) está fijada en `docker/milo.repos`, el archivo donde se listan los drivers externos que se descargan al construir la imagen.
- Usuario `ros` con el mismo UID/GID que el usuario del PC, para que los archivos compilados no queden a nombre de root. Pertenece a `video` y `dialout` (GPU y puertos serie).

### Capas de docker compose

| Archivo | Cuándo se usa | Qué agrega |
| --- | --- | --- |
| `compose.yaml` | siempre | contenedor `milo`, red e IPC del host (ROS 2 se ve en la red), X11 para ventanas, montaje de `ros2_ws`, caché de modelos de Gazebo |
| `compose.dri.yaml` | si el PC tiene `/dev/dri` (en WSL2 no) | la GPU Intel/AMD (`/dev/dri`) para OpenGL |
| `compose.nvidia.yaml` | si hay `nvidia-smi` y el runtime de NVIDIA, salvo con `cpu` o `software` | la GPU NVIDIA |
| `compose.robot.yaml` | `robot.sh` | modo privilegiado y `/dev` completo (USB del lidar y del hoverboard) |

### Comandos

`sim.sh` y `robot.sh` comparten las funciones de `docker/lib.sh`. Si el workspace nunca se compiló, lo compilan al arrancar.

| Comando | Qué hace |
| --- | --- |
| `./sim.sh` | Gazebo + Milo (brazo bloqueado) + filtro de seguridad + slam_toolbox + RViz |
| `./sim.sh brazo` | Gazebo + Milo con brazo, lift y pinza controlados + MoveIt 2 + cámara + mesa de prueba + marcador en RViz |
| `./sim.sh cpu · software · sin-gazebo` | sin NVIDIA · render por CPU (si las ventanas se ven negras) · sin ventana de Gazebo |
| `./sim.sh gpu` | muestra con qué tarjeta dibuja el contenedor (`llvmpipe` = CPU) |
| `./sim.sh teleop` | teclado → `/cmd_vel_teleop` (entrada del filtro de seguridad) |
| `./sim.sh mapa [nombre]` | guarda el mapa en `andesrobot_slam/maps/` (.pgm + .yaml) |
| `./sim.sh shell · build · stop` | terminal en el contenedor · `colcon build --symlink-install` · apagar el contenedor |
| `./robot.sh` | Milo físico: hoverboard + lidar + filtro + slam_toolbox (+ RViz si hay pantalla). Puertos con `LIDAR=… HOVER=…` |
| `./robot.sh puertos · rviz` | lista los USB conectados (para las reglas udev) · RViz de mapeo, en Milo o en otro PC de la misma red |

> **No compilar con `colcon build` fuera de Docker dentro de `ros2_ws`.** El contenedor reutiliza `ros2_ws/install/` y un build del PC deja rutas que no existen adentro. Para correr sin Docker se compila en otra carpeta (`--build-base /tmp/milo_build --install-base /tmp/milo_install`).

Con `--symlink-install`, los `.py`, `.xacro` y `.yaml` editados se toman al relanzar; solo los archivos nuevos y el código C++ exigen `./sim.sh build`.

<a id="arquitectura"></a>

## 3. Paquetes y flujo de datos

> **En palabras simples:** El software está dividido en paquetes, cada uno con una tarea (describir el robot, mover el brazo, frenar ante obstáculos…). Los programas se hablan mandándose mensajes por canales con nombre ([topic](#g-topic)s).

| Paquete | Función |
| --- | --- |
| `andesrobot_description` | URDF/xacro, mallas STL, `rsp.launch.py`, `display.launch.py` (RViz con sliders). Única fuente de la geometría. |
| `andesrobot_gazebo` | `sim.launch.py` (mundo + robot_state_publisher + spawn, brazo bloqueado) y la arena de mapeo |
| `andesrobot_bringup` | launches de nivel superior: `sim_mapping`, `robot`, `robot_mapping`, `rviz_mapping`; controladores de la base real |
| `andesrobot_safety` | `safety_filter`: frena antes de los obstáculos. Matemática en `logic.py` (con pruebas) |
| `andesrobot_slam` | `laser_filters` (quita la columna del scan) + slam_toolbox, y la carpeta de mapas |
| `andesrobot_arm` | cinemática e IK, nodos `arm_ik_node`, `arm_moveit_node` y `arm_marker_node`, controladores y launch del brazo en Gazebo, figuras |
| `andesrobot_moveit_config` | configuración de MoveIt 2 del brazo: SRDF, cinemática (KDL), límites, controladores, planificadores (OMPL) y OctoMap |
| `drivers/hoverboard_hardware_interface` | plugin C++ de ros2_control para las ruedas reales (puerto serie) |

Este informe sigue ese orden de prioridad: la **Parte II** es el brazo (el trabajo de este equipo), con su modelo, su hardware, su cinemática, su simulación y la cámara de la pinza. La **Parte III** resume la base móvil, que desarrolla otro equipo, como contexto. El flujo de datos del brazo está en la [sección 13](#brazo-sim) y el de la base en la [sección 16](#gazebo).

# Parte II · El brazo

*El trabajo de este equipo: modelo, hardware, cinemática, simulación y la cámara de la pinza.*

<a id="modelo"></a>

## 4. Modelo del robot y medidas

> **En palabras simples:** Antes de calcular nada, el computador necesita un modelo del robot: qué piezas tiene, dónde está cada una y cómo se unen. Eso está en un archivo de texto llamado [URDF](#g-urdf). De ahí se sacan también las medidas reales del robot (alto, ancho, largo).

El modelo es `andesrobot.urdf.xacro`, que incluye otros archivos: colores y fricción (`materials`, `gazebo`), plugins de simulación (`sim`), el ros2_control de las ruedas reales (`ros2_control`) y el del brazo en Gazebo (`arm_control`). Sigue REP-103/105: +X adelante, +Y izquierda, +Z arriba.

En Fusion el robot se modeló girado 180° en Z. Por eso las uniones a nivel de la base llevan `rpy="0 0 π"` y las mallas tienen *origins* que las devuelven a su sitio (Fusion exporta cada malla en coordenadas del ensamblaje).

### Frames principales

| Frame | Dónde | Lo usan |
| --- | --- | --- |
| `base_footprint` | suelo, bajo el centro del eje de las ruedas; raíz del árbol | odometría, SLAM, filtro de seguridad, IK con lift |
| `base_link` | centro de los perfiles a la altura del eje, z = 0.08935 m (radio de rueda 0.08255 + 6.8 mm: con los soportes SK16 el eje queda bajo el origen) | chasis, ruedas, sensores |
| `laser` | centro óptico del C1: x = 0.408, z = 0.370 m | lidar (mismo frame en sim y real) |
| `imu_link_1` | x = 0.08, z = 0.143 m | IMU |
| `arm_base_link_1` | sobre el carro del lift; x = 0.1225, z = 0.927 m con el lift en 0 | IK de 6 ejes |
| `gripper_tcp` | 0.102 m hacia −X de `link_6_1`, entre los dedos | punta de la IK y marcador |

### Argumentos del xacro

| Argumento | Defecto | Efecto |
| --- | --- | --- |
| `lock_arm` | false | true = brazo, lift y dedos `fixed` en la **pose plegada** (lift −0.40 m, brazo recogido dentro de la huella de la base). Lo usa la simulación de mapeo: sin motores, el brazo se desplomaría |
| `simple_collision` | false | true = cajas en vez de mallas, incluida una caja fija para el brazo (los eslabones del brazo quedan sin colisión) |
| `sim_lidar / sim_imu` | true | apagar sensores simulados para depurar |
| `use_hardware / hoverboard_port` | false / `/dev/hoverboard` | agrega el ros2_control del hoverboard (robot real) |
| `arm_control / arm_controllers_file` | false / vacío | brazo, lift y pinza con ros2_control en Gazebo |
| `gripper_camera` | false | cámara Orbbec Gemini Plus detrás de la muñeca, con sus sensores en Gazebo (sección 14) |

![Vista 3D de Milo: base de perfiles con dos ruedas y rueda loca, columna vertical gris, y brazo azul de seis ejes con la pinza naranja arriba.](../../ros2_ws/src/andesrobot_arm/docs/figuras/fig_3d.png)

**Figura 1.** Modelo 3D generado a partir de las mallas de `andesrobot_description` (brazo en azul, pinza en naranja, columna y base en gris). Postura de ejemplo: joint_2 = 0.35, joint_3 = 0.9, joint_5 = 0.6 rad.

<p>
<img src="../../ros2_ws/src/andesrobot_arm/docs/figuras/fig_lateral.png" alt="Vista lateral de Milo con cotas: largo 0.558 m, altura 1.786 m con el brazo vertical, altura sin el brazo 1.510 m, base del brazo a 0.927 m." width="48%">
<img src="../../ros2_ws/src/andesrobot_arm/docs/figuras/fig_frontal.png" alt="Vista frontal de Milo con cotas: ancho 0.504 m y separación entre ruedas 0.3125 m." width="48%">
</p>

**Figura 2.** Vista lateral (X-Z), brazo en cero y lift en 0. El frente está a la derecha; el eje de las ruedas en x = 0.

**Figura 3.** Vista frontal (Y-Z). +Y es la izquierda del robot.

**Método de medición:** el script `andesrobot_arm/scripts/figuras.py` coloca cada malla STL donde la pone el URDF y toma los extremos de sus vértices. Un vértice $`\mathbf v`$ (en mm) del eslabón $`L`$ queda en el mundo en:

```math
\mathbf p_w = {}^{w}T_{L}(\mathbf q)\; T_{\text{vis}}\; \begin{bmatrix} s\,\mathbf v \\ 1 \end{bmatrix}, \qquad s = 0.001\ \text{m/mm}
```

$`{}^{w}T_{L}`$ es la pose del eslabón (cinemática directa, sección 7) y $`T_{\text{vis}}`$ el `<visual><origin>` del URDF. Las dimensiones son $`\max_i p_{w,i} - \min_i p_{w,i}`$ en cada eje.

**Se lee así:** para saber dónde queda en el mundo un punto de la malla 3D de una pieza, se pasa de milímetros a metros (×0.001), se aplica la posición de la malla dentro de su pieza y después la posición de la pieza en el robot.

- $`\mathbf v`$: un vértice (esquina) de la malla, en mm, tal como sale del CAD.
- $`s`$: factor de mm a m.
- $`T_{\text{vis}}`$, $`{}^{w}T_{L}`$: dónde va la malla en su pieza, y dónde está la pieza.

**Ejemplo:** haciendo esto con todos los vértices del robot y tomando el más alto y el más bajo se obtiene la altura total de 1.786 m.

### Medidas

| Medida | Valor | Nota |
| --- | ---: | --- |
| Largo (X) | 0.558 m | de −0.122 a +0.436 m (el frente es el lidar) |
| Ancho (Y) | 0.504 m | de −0.252 a +0.252 m |
| Altura, brazo vertical, lift en 0 / +0.6 m | 1.786 / 2.386 m | con el lift abajo lo más alto es la columna (1.61 m, README del equipo) |
| Altura sin el brazo | 1.510 m | la cabeza (RealSense + pantalla), en la cara frontal de la columna; el lidar está a 0.370 m |
| Rueda: diámetro / radio / ancho | 0.1651 / 0.08255 / 0.045 m | rueda de hoverboard de 6.5" |
| Separación entre ruedas | 0.3604 m | centro a centro de la banda, según `ROBOT.md`. Las mallas de la rev. 1 dan 0.3125 y los orígenes de los joints 0.3155: no cuadra, lo tiene que revisar el equipo de la base |
| Rueda loca | x = 0.349 m | de 3", con freno |
| Columna | 6 × 6 cm | perfil V-slot 6060 de 1.5 m sobre el eje de ruedas |
| Carrera del lift | −0.4 a +0.6 m | 150 N, 0.20 m/s; base del brazo entre z = 0.527 y 1.527 m |

<a id="cadena"></a>

## 5. Cadena cinemática

> **En palabras simples:** El brazo es una cadena: base → motor → pieza → motor → pieza … → pinza. Esta sección lista cada eslabón de la cadena, cuánto mide y alrededor de qué eje gira, y lo compara con lo que dice el fabricante.

El trabajo del brazo empezó en un workspace aparte (`preparacion_ws`) y se migró a `milo_ws`, cuya descripción tiene exactamente la misma cadena del brazo. No se duplicó el URDF: se agregó lo necesario a `andesrobot_description` y el resto va en `andesrobot_arm`.

La cadena va de `arm_base_link_1` a `gripper_tcp`. Cada articulación tiene un desplazamiento fijo (`origin`) respecto al eslabón anterior y un eje de giro:

| Articulación | Tipo | Desplazamiento xyz (m) | Distancia | Eje local | Eje en el mundo (q = 0) | Límites |
| --- | --- | --- | ---: | --- | --- | --- |
| `vertical_lift_joint` | prismática | `(−0.06, 0, 0.75)` | — | `+Z` | `+Z` | −0.4 … 0.6 m |
| `joint_1` | rotativa | `(0, 0, 0)` | 0 | `+Z` | `+Z` | ±π (provisorio) |
| `joint_2` | rotativa | `(−0.065, 0, 0.056)` | 0.086 m | `−X` | `+X` | ±π (provisorio) |
| `joint_3` | rotativa | `(−0.001077, 0, 0.350077)` | **0.350 m** | `+X` | `−X` | ±π (provisorio) |
| `joint_4` | rotativa | `(0.026, 0, 0.3235)` | **0.325 m** | `−X` | `+X` | ±π (provisorio) |
| `joint_5` | rotativa | `(−0.0495, 0, 0.04)` | 0.064 m | `+Z` | `+Z` | ±π (provisorio) |
| `joint_6` | rotativa | `(−0.041, 0, 0.0495)` | 0.064 m | `−X` | `+X` | ±π (provisorio) |
| `gripper_tcp_joint` | fija | `(−0.102, 0, 0)` | 0.102 m | — | — | — |

Desde la rev. 1 del modelo (8 de noviembre de 2026) el brazo va atornillado directo a la placa del carro, sin la base redonda impresa: `joint_1` está en el origen de `arm_base_link_1` (antes, 37 mm arriba), y el brazo entero quedó 30 mm más bajo respecto al suelo (−37 mm del brazo, +6.8 mm de `base_link`). El eje en el mundo difiere del local por la corrección de 180° en Z de la base. El brazo mide 0.350 m (joint_2 → joint_3) y el antebrazo 0.325 m (joint_3 → joint_4). Los límites provisorios están en las propiedades `arm_lower`, `arm_upper`, `arm_effort` (20 N·m) y `arm_velocity` (1 rad/s); los topes de cada articulación (`joint_N_lower`, `joint_N_upper`) parten de `arm_lower` y `arm_upper` y se cambian uno por uno cuando se miden (hoja de medición: `docs/medicion_brazo.md`).

![Dos paneles. Izquierda: Milo de perfil con la cadena del brazo dibujada en tres alturas del lift, la carrera del lift de 1.000 m y cotas de altura del TCP de 1.346, 1.746 y 2.346 m; arriba, el desplazamiento total del lift al TCP, ΔX 0.3251 y ΔZ 0.8866. Derecha: detalle de la cadena con lift en 0 y una etiqueta por tramo con ΔX, ΔZ y distancia, desde vertical_lift_joint hasta el TCP.](../../ros2_ws/src/andesrobot_arm/docs/figuras/fig_cadena.png)

**Figura 4.** Cadena de 7 ejes con el brazo en cero, proyectada en X-Z. **Izquierda:** la cadena en las tres alturas del lift (−0.4, 0 y +0.6 m), la carrera de 1.000 m medida en el origen de `vertical_lift_joint`, la altura del TCP sobre el suelo en cada caso y el desplazamiento total lift → TCP, que no cambia con la altura. **Derecha:** cada tramo con ΔX, ΔZ y su distancia; entre paréntesis, el eje de giro en el frame del mundo. Con el brazo en cero todos los ΔY son 0. Generada por `scripts/figuras.py`.

- Con joint_1 = 0, los ejes de joint_2, 3, 4 y 6 son paralelos a X: el brazo se dobla en el plano Y-Z (hacia los lados). Para trabajar al frente, joint_1 tiene que girar.
- La muñeca **no es esférica**: joint_4 y joint_6 son paralelos y están a unos 9 cm. No hay solución cerrada de la cinemática inversa; se usa un método numérico (sección 10).

### Distancias entre articulaciones en coordenadas globales

En la cadena de 7 ejes el prismático es la primera articulación: en el código se llama `vertical_lift_joint`, y `joint_1` es la base giratoria. Las posiciones están en `base_footprint` (suelo bajo el eje de las ruedas), con todas las articulaciones en 0 y el lift en 0. En esa pose el brazo apunta hacia arriba y la pinza hacia +X.

| Punto | X (m) | Y (m) | Z (m) |
| --- | ---: | ---: | ---: |
| `vertical_lift_joint` | 0.0300 | 0 | 0.8596 |
| `joint_1` | 0.1225 | 0 | 0.9271 |
| `joint_2` | 0.1875 | 0 | 0.9831 |
| `joint_3` | 0.1886 | 0 | 1.3332 |
| `joint_4` | 0.1626 | 0 | 1.6567 |
| `joint_5` | 0.2121 | 0 | 1.6967 |
| `joint_6` | 0.2531 | 0 | 1.7462 |
| `gripper_tcp` | 0.3551 | 0 | 1.7462 |

Cada tramo se descompone en dos partes. La parte **perpendicular** a los ejes es el largo útil del eslabón. La parte **a lo largo del eje** es un desplazamiento que corre el plano en que trabaja el brazo. Cuando dos ejes se cortan, no hay largo perpendicular.

| Tramo | ΔX | ΔY | ΔZ | Distancia | Ejes | Largo útil / desplazamiento |
| --- | ---: | ---: | ---: | ---: | --- | --- |
| `lift → joint_1` | 0.0925 | 0 | 0.0675 | 0.1145 | paralelos (Z) | 0.0925 horizontal hasta el eje de joint_1; 0.0675 vertical |
| `joint_1 → joint_2` | 0.0650 | 0 | 0.0560 | 0.0858 | se cortan (Z, X) | 0.056 de altura; 0.065 corre el plano del brazo respecto al eje de joint_1 |
| `joint_2 → joint_3` | 0.0011 | 0 | 0.3501 | 0.3501 | paralelos (X) | **0.3501 brazo**; 0.0011 a lo largo del eje |
| `joint_3 → joint_4` | −0.0260 | 0 | 0.3235 | 0.3245 | paralelos (X) | **0.3235 antebrazo**; −0.026 a lo largo del eje |
| `joint_4 → joint_5` | 0.0495 | 0 | 0.0400 | 0.0636 | se cortan (X, Z) | 0.0495 a lo largo de joint_4; 0.040 a lo largo de joint_5 |
| `joint_5 → joint_6` | 0.0410 | 0 | 0.0495 | 0.0643 | se cortan (Z, X) | 0.0495 a lo largo de joint_5; 0.041 a lo largo de joint_6 |
| `joint_6 → gripper_tcp` | 0.1020 | 0 | 0 | 0.1020 | sobre el eje de joint_6 | 0.102: el TCP está en el eje de giro de la pinza |

### Totales hasta la pinza

| Desde | ΔX | ΔY | ΔZ | En línea recta (pose cero) | Suma de tramos |
| --- | ---: | ---: | ---: | ---: | ---: |
| `vertical_lift_joint` (prismático) | 0.3251 | 0 | 0.8866 | 0.9443 | 1.1048 |
| `joint_1` (base giratoria) | 0.2326 | 0 | 0.8191 | 0.8515 | 0.9903 |
| `joint_2` (hombro) | 0.1676 | 0 | 0.7631 | 0.7813 | 0.9045 |

La distancia más grande que puede haber entre el hombro y el TCP es **0.843 m** (buscada en todas las posturas). Es menor que la suma de tramos (0.905 m) porque los desplazamientos a lo largo de los ejes y la muñeca no se alinean nunca en una sola recta. En la pose cero, ΔY = 0 porque con joint_1 = 0 el brazo se dobla en el plano Y-Z: la componente Y aparece al mover joint_2 y joint_3.

### Comparación con el DH oficial del EB300

La página del fabricante publica los parámetros Denavit-Hartenberg del EB300 (imagen guardada en `docs/hardware/brazo_eb300/carrusel/`). Midiendo las mismas distancias entre ejes en el URDF:

| Parámetro DH | Qué mide | URDF | EB300 |
| --- | --- | ---: | ---: |
| `d₁` | base → eje del hombro | 56.0 mm (93.0 con la base redonda impresa) | 95 mm |
| `a₂` | brazo (hombro → codo) | 350.1 mm | 348 mm |
| `a₃` | antebrazo (codo → muñeca 1) | 323.5 mm | 318 mm |
| `d₄` | desplazamiento lateral del eje de joint_1 al de la muñeca 2 | **89.6 mm** | **122 mm** |
| `d₅` | eje de la muñeca 1 → eje de la muñeca 3 | **89.5 mm** | **99 mm** |
| `d₆` | eje de la muñeca 2 → brida | **41 mm** | **57 mm** |

El brazo y el antebrazo coinciden con el EB300 a pocos milímetros, pero la muñeca del CAD es más compacta: 32 mm menos de desplazamiento lateral y 10–16 mm menos entre ejes. La cinemática no se cambió: hay que decidir cuál representa el brazo real, idealmente midiéndolo.

> **Los orígenes están en los acoplamientos.** Cada `origin` del URDF es el punto donde Fusion definió la unión entre dos piezas, no necesariamente el centro del motor. Sobre el propio eje, ese punto no cambia el movimiento. Pero los desplazamientos a lo largo de los ejes (0.065, 0.0011, −0.026, 0.0495, 0.041 m) sí corren el plano del brazo, así que conviene confirmarlos en el robot real.

<a id="hardware"></a>

## 6. Hardware real y masas del brazo

> **En palabras simples:** Qué brazo, pinza y motores son en la realidad, y cuánto pesan. El peso importa porque los motores tienen que levantarlo: si el modelo pesa distinto que el robot, la simulación engaña. Se corrigió el modelo para que pese lo que el robot real (8.05 kg el brazo).

El CAD de Fusion describe la forma del brazo, pero no su hardware: los motores no están, y cada masa es la pieza maciza con el material que tenía asignado en el CAD. Esta sección reúne el hardware real (brazo EB300, pinza EBG-20) y cómo se corrigieron las masas del URDF. Los documentos de cada pieza están en `docs/hardware/` (en la raíz del repo).

### Brazo real: EB300 de Toolbox Robotics

Brazo colaborativo de 6 ejes impreso en 3D (PLA+, ABS o PA-CF), con tubos de ABS de 3" y 2". Ninguno de sus componentes de hardware está en las masas del URDF:

| Articulación | Motor (guía eléctrica) | Torque de retención | Corriente | Masa del motor |
| --- | --- | ---: | ---: | ---: |
| `joint_1` | NEMA23 82 mm + reductor EBA-23 | 2.4 N·m | 4.0 A | ≈ 1.1 kg |
| `joint_2` | NEMA23 82 mm + reductor EBA-23 | 2.4 N·m | 4.0 A | ≈ 1.1 kg |
| `joint_3` | NEMA23 76 mm + reductor EBA-23 | 1.85 N·m | 2.8 A | ≈ 1.07 kg |
| `joint_4 · joint_5 · joint_6` | NEMA17 60 mm + reductor EBA-17 | 0.65 N·m | 2.1 A | ≈ 0.41 kg c/u |
| **Motores sin reductores** |  |  |  | **≈ 4.5 kg** |

El motor de cada articulación sale de la guía eléctrica del fabricante (págs. 22–27); torque y corriente, de su documento de ensamblaje (pág. 4). Control: Arduino MEGA 2560 + 6 drivers TB6600 + fuente 24 V 15 A, que van en la base, no en el brazo.

Masas: el datasheet del NEMA23 de 82 mm (23HS32-4004S, que coincide en 2.4 N·m y 4.0 A) no trae la masa, así que se extrapoló. Las otras dos salen de las tablas de los datasheets CUI/LIN del proyecto para el largo de cuerpo más cercano (3.10" → 2.35 lb; 2.34" → 0.90 lb). Los documentos del fabricante no traen modelo Denavit-Hartenberg ni medidas de los eslabones. Todo está guardado en `docs/hardware/` (en la raíz del repo).

> **Solo los motores pesan más que todo el brazo del URDF (4.42 kg),** y faltan los reductores EBA. Los NEMA23 van en las tres primeras articulaciones, las que más cargan.

### Pinza real: EBG-20 de Toolbox Robotics

Pinza paralela de piñón y cremalleras, movida por un servo MG99x (en la lista de materiales: "MG99 or +"). Sus planos y mallas confirman que es la pinza del URDF: el cuerpo mide 85 × 65 × 52 mm, igual que `link_6_1` (85 × 65 mm en Y-Z), y las piezas de cada dedo suman 21.1 cm³, exactamente el volumen de cada dedo del URDF.

| EBG-20 | Valor | Cómo sale |
| --- | ---: | --- |
| Piezas impresas (15) | 156 cm³ | volumen de sus mallas STL |
| Masa impresa en ABS, maciza | 0.17 kg | 156 cm³ × 1.06 g/cm³; con relleno parcial pesa menos |
| Servo MG99x + tornillos e insertos M3/M4 | ≈ 0.07 kg | servo MG996R típico ≈ 55 g |
| **Pinza completa, estimada** | **≤ 0.23 kg** | **máximo, con piezas macizas; contra **1.07 kg** en el URDF** |

### Con qué densidad calculó Fusion las masas

Dividiendo la masa de cada link por el volumen de su malla se ve qué material tenía asignado en el CAD:

| Links | Densidad | Material que corresponde | Consecuencia |
| --- | ---: | --- | --- |
| base, columna, ruedas, carro del lift, `arm_base_link_1`, `link_1_1` … `link_5_1` | 1.06 g/cm³ | ABS, **macizo** (100 % de relleno) | Las piezas impresas con relleno parcial pesan menos; los tubos, perfiles y metales no están representados |
| `link_6_1` y los dos dedos (la pinza) | 7.85 g/cm³ | **acero**: el material por defecto de Fusion | La pinza pesa 1.07 kg en el URDF; impreso en ABS pesa menos de 0.23 kg |

### Masas corregidas en el URDF

Las tablas de arriba son las masas originales del CAD. En `andesrobot.urdf.xacro` ya están corregidas:

- **Pinza:** masa e inercia de `link_6_1` y los dedos multiplicadas por 1.06 / 7.85 (de acero a ABS, propiedad `gripper_mass_scale`): de 1.07 a 0.144 kg. El servo (55 g) va en el cuerpo de la pinza.
- **Motores:** cada uno es un link fijo con solo masa e inercia (`motor_joint_1` … `motor_joint_6`), en el eslabón **anterior** a la articulación que mueve y sobre su eje, como muestran las vistas explosionadas del fabricante. Gazebo funde los links fijos con su padre, así que la masa, el centro de masa y la inercia del eslabón quedan bien sin tocar los valores del CAD. Las masas son propiedades (`nema23_82_mass`, …) con su fuente en los comentarios.
- **Reductores EBA:** en 0 hasta tener sus modelos.

|  | CAD | Corregido |
| --- | ---: | ---: |
| Pinza (`link_6_1` + dedos + servo) | 1.070 kg | 0.199 kg |
| Motores | — | 4.500 kg |
| **Brazo completo** | **4.42 kg** | **8.05 kg** |
| **Robot completo** | **30.39 kg** | **34.02 kg** |

### Masas de la rev. 1 del modelo (8 de noviembre de 2026)

El equipo de estructura fusionó este modelo con el suyo (repositorio `Structure-Embedded-Systems_MILO`, carpeta `milo_description`), y `andesrobot_description` se reemplazó por esa versión. Para el brazo cambian tres cosas: va sin la base redonda impresa (sección 5), las piezas impresas tienen la masa de su impresión real (PLA con 4 paredes, 7 capas de techo y piso y 60 % de relleno, calculada por vóxeles en vez de pieza maciza), y los motores son los **instalados**, no los de la guía del fabricante:

| Articulación | Motor instalado | Torque de retención | Masa |
| --- | --- | ---: | ---: |
| `joint_1` · `joint_3` | NEMA23 | 1.26 N·m | 0.70 kg c/u |
| `joint_2` | NEMA23 | 3 N·m | 1.60 kg |
| `joint_4` · `joint_5` · `joint_6` | NEMA17 | — | 0.28 kg c/u |

Reductores EBA-23 y EBA-17 de 38.4:1, drivers a 800 pasos por vuelta. La pinza ya no se escala de acero a ABS (`gripper_mass_scale` desapareció): sus piezas también salen por vóxeles.

|  | Antes (sección 6, arriba) | Rev. 1 |
| --- | ---: | ---: |
| Eslabones impresos (`link_1_1` … `link_5_1`) | 2.975 kg | 2.604 kg |
| Pinza (`link_6_1` + dedos + servo) | 0.199 kg | 0.189 kg |
| Motores | 4.500 kg | 3.840 kg |
| **Brazo completo, sin la cámara** | **8.05 kg** | **6.63 kg** |
| Cámara de la pinza con su soporte | 0.16 kg | 0.16 kg |
| Carro del lift | 0.43 kg | 0.80 kg (estimado) |
| **Robot completo** | **34.0 kg** (con 12 kg de lastre) | **36.8 kg** (sin lastre) |

Con estas masas, `scripts/calcular_torques.py` (estático, 20 000 posturas al azar, sin carga en la pinza) da como máximo **17.8 N·m en joint_2** y **6.2 N·m en joint_3** (antes 23 y 8 N·m): los dos ya quedan bajo el límite provisorio de 20 N·m. Ese script todavía compara con los torques de retención de la guía (2.4, 2.4, 1.85 y 0.65 N·m), no con los de los motores instalados. Sigue siendo preliminar: faltan las partes metálicas de los reductores y pesar las piezas reales.

Las tablas siguientes son el historial de las masas de antes de la rev. 1. Con las masas nuevas la cadena de la IK no cambia, las 6 pruebas de ese momento pasan (hoy el brazo tiene 11), y en Gazebo la pinza sigue llegando a las poses de prueba con menos de 0.1 mm de error. Queda pendiente pesar las piezas impresas reales y recalcular los torques de joint_2 y joint_3 para reemplazar el límite provisorio de 20 N·m. Un cálculo preliminar con las masas de hoy (`andesrobot_arm/scripts/calcular_torques.py`, estático, barrido de posturas al azar) da un torque máximo de unos 23 N·m en joint_2 y 8 N·m en joint_3, sin carga en la pinza: joint_2 ya supera el límite provisorio. Es un resultado preliminar: las piezas impresas están como ABS macizo (pesan de más) y faltan los reductores (pesan de menos).

<a id="fk"></a>

## 7. Cinemática directa

> **En palabras simples:** La [cinemática directa](#g-cinematica-directa) responde: *«si cada motor está en tal ángulo, ¿dónde queda la pinza?»*. Se calcula encadenando, desde el suelo hasta la pinza, el desplazamiento y el giro que aporta cada pieza. Es como seguir instrucciones: «sube 0.75 m, avanza 9 cm, gira 20°, sube 35 cm…». Los símbolos están dibujados en la [figura A](#fig-articulaciones).

**Para qué:** calcular dónde queda la pinza dados los ángulos. La usan la inversa, el jacobiano, las mediciones y las figuras.

**Método:** producto de transformaciones homogéneas leídas del URDF procesado (`ArmKinematics` en `kinematics.py`, solo numpy). No hay tabla Denavit-Hartenberg: el código recorre el URDF desde la punta hasta la base, así que un cambio en el xacro se refleja solo. Lee el xacro **instalado** con `lock_arm:=false`.

```math
{}^{b}T_{e}(\mathbf q) \;=\; \prod_{i=1}^{n} T_{o,i}\; M_i(q_i)
```

$`T_{o,i}`$ es el `origin` fijo de la articulación $`i`$ y $`M_i(q_i)`$ su movimiento. Las articulaciones fijas aportan solo $`T_{o,i}`$.

**Se lee así:** la pose de la pinza vista desde la base es el producto, en orden, de lo que aporta cada articulación: primero su posición fija en la pieza anterior ($`T_{o,i}`$, «dónde está montado el motor») y después su movimiento ($`M_i(q_i)`$, «cuánto giró o se deslizó»).

- $`\mathbf q`$: la posición de los 7 motores.
- $`n`$: cantidad de uniones de la cadena (11, contando las fijas).
- $`\prod`$: multiplicar todas las matrices, de la base a la pinza.

**Ejemplo:** con todos los motores en cero, el producto da la pinza en (0.355, 0, 1.776) m: 35.5 cm delante y 1.78 m sobre el suelo. Si solo el lift sube 0.1 m, la pinza sube exactamente 0.1 m: (0.355, 0, 1.876).

```math
T_{o} = \begin{bmatrix} R_{\text{rpy}} & \mathbf t \\ \mathbf 0^\top & 1 \end{bmatrix}, \qquad R_{\text{rpy}}(\phi,\theta,\psi) = R_z(\psi)\,R_y(\theta)\,R_x(\phi)
```

Convención URDF: *roll* $`\phi`$, *pitch* $`\theta`$, *yaw* $`\psi`$, en ejes fijos.

**Se lee así:** la transformación fija de cada unión se arma con dos datos del URDF: una traslación $`\mathbf t`$ («moverse x, y, z metros») y una rotación $`R`$ dada por tres ángulos (roll, pitch, yaw). La matriz de 4×4 junta las dos cosas para poder encadenarlas multiplicando.

- $`\phi, \theta, \psi`$: giro alrededor de X, de Y y de Z (ver «roll, pitch, yaw» en el glosario).
- $`R_z(\psi)\,R_y(\theta)\,R_x(\phi)`$: se gira primero en X, luego en Y, luego en Z.
- La última fila $`(0, 0, 0, 1)`$ es un truco para que traslación y rotación quepan en una sola multiplicación.

**Ejemplo:** la columna está montada con yaw = π (180°): por eso su X apunta hacia atrás del robot.

```math
M_i^{\text{rot}}(q) = \begin{bmatrix} I + \sin q\,[\mathbf k]_\times + (1-\cos q)\,[\mathbf k]_\times^2 & \mathbf 0 \\ \mathbf 0^\top & 1 \end{bmatrix}, \qquad M_i^{\text{pris}}(d) = \begin{bmatrix} I & d\,\mathbf k \\ \mathbf 0^\top & 1 \end{bmatrix}
```

Fórmula de Rodrigues para articulaciones rotativas con eje unitario $`\mathbf k`$; traslación a lo largo de $`\mathbf k`$ para las prismáticas (el lift). $`[\mathbf k]_\times`$ es la matriz antisimétrica del producto cruz.

**Se lee así:** el movimiento de un motor. Si es rotativo, gira un ángulo $`q`$ alrededor de su eje $`\mathbf k`$ (fórmula de Rodrigues, la receta estándar para girar alrededor de un eje cualquiera). Si es prismático (el lift), se desliza una distancia $`d`$ a lo largo de $`\mathbf k`$.

- $`\mathbf k`$: dirección del eje del motor (por ejemplo, Z = vertical).
- $`I`$: la matriz identidad, «no girar nada».
- $`[\mathbf k]_\times`$: una forma de escribir el producto cruz con $`\mathbf k`$ como matriz.

**Ejemplo:** joint_1 gira alrededor de Z vertical. Con $`q`$ = 90° (1.571 rad), un punto que estaba 0.3 m adelante del eje queda 0.3 m a la izquierda.

Con todo en cero, el TCP queda en $`(-0.2326,\ 0,\ 0.8191)`$ m respecto a `arm_base_link_1` (lo comprueba una prueba) y en $`(0.3551,\ 0,\ 1.7462)`$ m respecto a `base_footprint` con el lift en 0.

<a id="tcp"></a>

## 8. Punto de agarre (TCP)

> **En palabras simples:** Cuando se le pide al robot «lleva la pinza aquí», hay que decidir qué punto exacto de la pinza es el que va «aquí». Ese punto es el [TCP](#g-tcp): se eligió el centro entre los dedos, donde queda el objeto al agarrarlo.

Cuando se manda una pose, lo que llega a ella es el TCP. El origen de `link_6_1` está 10 cm detrás de los dedos; el TCP es el centro de la zona de agarre. Se midió colocando las mallas de los dedos en el frame de `link_6_1` y analizándolas por cortes a lo largo de X.

| Resultado (frame link_6_1) | Valor |
| --- | ---: |
| Dirección en la que apunta la pinza | −X |
| Punta de los dedos | x = −0.1224 m |
| Cara interna de los dedos (contacto) | x = −0.083 a −0.121 m |
| Dedo derecho / izquierdo en la punta | y ∈ [0.0085, 0.019] / [−0.019, −0.0085] m |
| Simetría en Z | z ∈ [−0.0106, 0.0104] m |
| Dirección de cierre | eje Y |
| **TCP elegido** (mitad de la cara de contacto) | **(−0.102, 0, 0) m** |

```math
g(q_f) = 0.017 + 2\,q_f \quad\Rightarrow\quad g \in [0.003,\ 0.049]\ \text{m para } q_f \in [-0.007,\ 0.016]\ \text{m}
```

Apertura entre las caras internas en función de `right_finger_joint`; el izquierdo va en espejo (−$`q_f`$): en el URDF lo imita con multiplicador −1 (*mimic*), y en la simulación del brazo cada dedo tiene su propio control y se mandan los dos con valores opuestos. Con $`q_f = 0`$ quedan 17 mm.

**Se lee así:** la abertura de la pinza ($`g`$, distancia entre las caras de los dedos) depende de cuánto se desliza el dedo derecho ($`q_f`$). Es «2 ×» porque el dedo izquierdo copia al derecho en espejo: cada milímetro que se abre uno, se abre también el otro.

**Ejemplo:** $`q_f`$ = 0.010 m → $`g`$ = 0.017 + 0.020 = 0.037 m: la pinza abre 37 mm. Cerrada al máximo ($`q_f`$ = −0.007) quedan 3 mm.

En el xacro, `gripper_tcp` es un eslabón sin masa unido a `link_6_1` por una articulación fija. Para poner el TCP en la punta de los dedos basta cambiar su `origin` a −0.1224.

<a id="jacobiano"></a>

## 9. Jacobiano

> **En palabras simples:** El [jacobiano](#g-jacobiano) responde: *«si muevo un poquito este motor, ¿cuánto y hacia dónde se mueve la pinza?»*. Es una tabla con una columna por motor. Es la herramienta que usa la cinemática inversa para saber qué motor conviene mover en cada paso. Los símbolos están dibujados en la [figura A](#fig-articulaciones).

Relaciona velocidades articulares con la velocidad del TCP; la cinemática inversa lo usa en cada iteración. Es el jacobiano geométrico, calculado a partir de los frames de cada articulación.

```math
J = \begin{bmatrix} J_v \\ J_\omega \end{bmatrix} \in \mathbb R^{6\times n}, \qquad
       J_i = \begin{cases} \begin{bmatrix} \mathbf z_i \times (\mathbf p_e - \mathbf p_i) \\ \mathbf z_i \end{bmatrix} & \text{rotativa} \\[10pt] \begin{bmatrix} \mathbf z_i \\ \mathbf 0 \end{bmatrix} & \text{prismática} \end{cases}
```

$`\mathbf z_i = R_i\,\mathbf k_i`$ es el eje de la articulación $`i`$ en el frame base, $`\mathbf p_i`$ su posición y $`\mathbf p_e`$ la del TCP.

**Se lee así:** el jacobiano $`J`$ tiene 6 filas (3 de velocidad lineal de la pinza, $`J_v`$, y 3 de velocidad de giro, $`J_\omega`$) y una columna por motor. La columna $`i`$ es la velocidad de la pinza si solo el motor $`i`$ se mueve a 1 rad/s (o 1 m/s el lift).

- Motor que gira: la pinza se mueve en círculo alrededor de su eje, como la punta de un minutero. Su velocidad es $`\mathbf z_i \times (\mathbf p_e - \mathbf p_i)`$: perpendicular al eje y a la línea que va del motor a la pinza, y mayor mientras más lejos esté la pinza.
- Motor que desliza (el lift): toda la pinza se mueve en la dirección del eje, sin girar.
- $`\mathbf z_i`$: eje del motor $`i`$; $`\mathbf p_i`$: dónde está el motor; $`\mathbf p_e`$: dónde está la pinza.

**Ejemplo:** un brazo estirado de 0.8 m que gira a 0.5 rad/s mueve la punta a 0.8 × 0.5 = 0.4 m/s. En Milo, en la postura de la figura 1, girar joint_2 5° (0.087 rad) mueve la pinza unos 5.8 cm.

```math
J_{v,i} \approx \frac{\mathbf p_e(\mathbf q + h\,\mathbf e_i) - \mathbf p_e(\mathbf q - h\,\mathbf e_i)}{2h}, \qquad h = 10^{-6}
```

Verificación: la parte lineal coincide con diferencias finitas centradas con tolerancia $`10^{-8}`$. La parte angular se valida de forma indirecta con las pruebas de cinemática inversa.

**Se lee así:** forma de comprobar el jacobiano «a lo bruto»: mover el motor $`i`$ un poquito hacia adelante y hacia atrás ($`h`$ = una millonésima), ver cuánto se movió la pinza con la cinemática directa y dividir por lo que se movió el motor. Si coincide con la fórmula de arriba, la fórmula está bien programada.

**Ejemplo:** si al mover un motor 0.000002 rad la pinza se corre 0.0000013 m, su columna vale 0.65 m/rad.

<a id="ik"></a>

## 10. Cinemática inversa

> **En palabras simples:** La [cinemática inversa](#g-cinematica-inversa) es el problema que de verdad importa: *«quiero la pinza aquí, apuntando así: ¿qué ángulo pongo en cada motor?»*. Como no hay una fórmula directa para este brazo, se resuelve por aproximaciones: se mide cuánto falta, se calcula con el jacobiano un pequeño movimiento que acerca, se aplica y se repite, hasta quedar a menos de 0.1 mm. Es como afinar una radio girando la perilla de a poco.

Dada una pose deseada $`T_d = (R_d, \mathbf p_d)`$, encontrar $`\mathbf q`$. Como la muñeca no es esférica, se usa mínimos cuadrados amortiguados (*damped least squares*, DLS), un método iterativo que se comporta bien cerca de singularidades.

### Error de pose

```math
\mathbf e = \begin{bmatrix} \mathbf e_p \\ \mathbf e_R \end{bmatrix} = \begin{bmatrix} \mathbf p_d - \mathbf p(\mathbf q) \\ \log\!\big(R_d\,R(\mathbf q)^\top\big)^\vee \end{bmatrix}
```

El error de orientación es el vector de rotación (eje × ángulo) que lleva la orientación actual a la deseada.

**Se lee así:** el error $`\mathbf e`$ dice cuánto falta para llegar. Tiene dos partes: cuánto falta en posición ($`\mathbf e_p`$, una flecha de donde está la pinza a donde debe estar) y cuánto falta en orientación ($`\mathbf e_R`$, el giro que habría que darle a la pinza para que apunte bien).

- $`\mathbf p_d`$, $`R_d`$: posición y orientación deseadas (la «d» es de deseada).
- $`\mathbf p(\mathbf q)`$, $`R(\mathbf q)`$: las actuales, de la cinemática directa.
- $`\log(\cdot)^\vee`$: convierte un giro en una flecha cuya dirección es el eje de giro y cuyo largo es el ángulo.

**Ejemplo:** si el objetivo está 10 cm más arriba y la pinza tiene que girar 30° alrededor de Z, $`\mathbf e_p`$ = (0, 0, 0.10) m y $`\mathbf e_R`$ = (0, 0, 0.524) rad.

```math
\theta = \arccos\!\left(\frac{\mathrm{tr}\,R - 1}{2}\right), \qquad
       \log(R)^\vee = \frac{\theta}{2\sin\theta}\begin{bmatrix} R_{32}-R_{23} \\ R_{13}-R_{31} \\ R_{21}-R_{12} \end{bmatrix}
```

Si $`\theta \approx 0`$ el resultado es cero; si $`\theta \approx \pi`$ el eje se obtiene de la parte simétrica de $`R`$, porque la fórmula se indefine.

**Se lee así:** receta para sacar de una matriz de rotación el ángulo girado ($`\theta`$) y el eje. La traza ($`\mathrm{tr}`$, suma de la diagonal) da el ángulo; las diferencias entre elementos opuestos de la matriz dan el eje.

**Ejemplo:** un giro de 90° alrededor de Z tiene diagonal (0, 0, 1): traza 1, $`(1-1)/2 = 0`$, $`\arccos 0`$ = 90°. Los casos 0° y 180° se tratan aparte porque la fórmula divide por $`\sin\theta`$, que ahí vale 0.

### Paso de actualización (DLS ponderado)

```math
\Delta\mathbf q = W^{-1} J^\top \left( J\,W^{-1} J^\top + \lambda^2 I \right)^{-1} \mathbf e
```

Solución de $`\min_{\Delta\mathbf q}\ \lVert J\Delta\mathbf q - \mathbf e\rVert^2 + \lambda^2\,\Delta\mathbf q^\top W \Delta\mathbf q`$. $`\lambda`$ evita pasos enormes cerca de singularidades. $`W = \mathrm{diag}(w_i)`$ da un costo a cada articulación: una con más peso se mueve menos.

**Se lee así:** el corazón de la cinemática inversa. Dado lo que falta ($`\mathbf e`$) y la sensibilidad de la pinza a cada motor ($`J`$), calcula cuánto mover cada motor ($`\Delta\mathbf q`$) para acercarse. Busca el movimiento que mejor reduce el error *sin* mover demasiado los motores.

- $`\lambda`$ (amortiguamiento, 0.01): un «freno». Sin él, cerca de una singularidad la fórmula pediría giros gigantes; con él, los pasos quedan razonables a cambio de converger un poco más lento.
- $`W`$ (pesos): el «costo» de mover cada motor. El lift tiene peso 10 y los demás 1, así que la fórmula prefiere mover el brazo.
- $`(\cdot)^{-1}`$: resolver un sistema de ecuaciones (6 ecuaciones, una por número del error).

**Ejemplo:** para subir la pinza 1 cm con el brazo en una postura cómoda, el paso sale casi todo en los motores del brazo; si el brazo ya está estirado hacia arriba y no puede subir más, solo el lift sirve y la fórmula lo usa.

```math
\Delta\mathbf q \leftarrow \Delta\mathbf q \cdot \min\!\left(1,\ \frac{\Delta_{\max}}{\lVert \Delta\mathbf q \rVert}\right), \qquad \mathbf q \leftarrow \mathrm{lim}(\mathbf q + \Delta\mathbf q)
```

**Se lee así:** si el paso calculado es muy grande (más de $`\Delta_{\max}`$ = 0.5 rad en total), se achica manteniendo su dirección. Después se suma a la postura actual y se respetan los límites de cada motor ($`\mathrm{lim}`$).

**Ejemplo:** un paso de largo 1.2 rad se multiplica por 0.5/1.2 = 0.42 y queda de 0.5 rad.

```math
\mathrm{lim}(q_i) = \begin{cases} \big((q_i - q_i^{\min}) \bmod 2\pi\big) + q_i^{\min} & \text{rotativa con } q_i^{\max} - q_i^{\min} \ge 2\pi \\ \mathrm{clip}(q_i,\ q_i^{\min},\ q_i^{\max}) & \text{otra con límites} \end{cases}
```

Con rangos de vuelta completa (los ±π provisorios) el ángulo da la vuelta en vez de recortarse; si no, una solución cerca de −π se quedaba pegada al límite.

**Se lee así:** cómo se respetan los límites. Si un motor puede dar la vuelta completa, un ángulo que se pasa de 180° se escribe como el mismo ángulo «por el otro lado» (como 270° = −90°). Si no, se recorta al límite.

**Ejemplo:** $`q`$ = 3.30 rad (189°) pasa a 3.30 − 2π = −2.98 rad (−171°): la misma posición física. El lift pedido en 0.7 m se recorta a 0.6 m, su tope.

### Convergencia y reinicios

Se itera hasta $`\lVert\mathbf e_p\rVert < 10^{-4}`$ m y $`\lVert\mathbf e_R\rVert < 10^{-3}`$ rad. El primer intento parte de la posición actual, para que la solución quede cerca. Si no converge, se reintenta desde configuraciones aleatorias dentro de los límites. Si ninguno converge, se devuelve el mejor (menor $`\lVert\mathbf e_p\rVert + 0.1\,\lVert\mathbf e_R\rVert`$) marcado como fallido y el nodo no mueve el brazo.

| Parámetro | Valor | Efecto |
| --- | ---: | --- |
| Amortiguamiento $`\lambda`$ | 0.01 | estabilidad cerca de singularidades |
| Paso máximo $`\Delta_{\max}`$ | 0.5 | evita saltos grandes |
| Iteraciones por intento / reinicios | 200 / 20 | robustez ante mínimos locales |
| Tolerancia de posición / orientación | 0.1 mm / 0.057° | criterio de éxito |
| Modo solo posición | opcional | usa solo las 3 filas de posición |

```math
R(x,y,z,w) = \begin{bmatrix} 1-2(y^2+z^2) & 2(xy - zw) & 2(xz + yw) \\ 2(xy + zw) & 1-2(x^2+z^2) & 2(yz - xw) \\ 2(xz - yw) & 2(yz + xw) & 1-2(x^2+y^2) \end{bmatrix}
```

```math
w = \tfrac12\sqrt{1+R_{11}+R_{22}+R_{33}},\quad x = \mathrm{sgn}(R_{32}-R_{23})\,\tfrac12\sqrt{1+R_{11}-R_{22}-R_{33}},\ \ldots
```

Conversión entre cuaterniones de ROS y matrices. El cuaternión se normaliza antes. Se verifica con 50 rotaciones aleatorias (ida y vuelta, error < $`10^{-9}`$).

**Se lee así:** ROS describe orientaciones con cuaterniones (4 números) y las cuentas usan matrices (9 números). Estas fórmulas convierten de uno a otro.

**Ejemplo:** el cuaternión (0, 0, 0, 1) es «sin girar» y da la matriz identidad. Un giro de 90° alrededor de Z es (0, 0, 0.7071, 0.7071).

<a id="lift"></a>

## 11. Inclusión del lift (7 ejes)

> **En palabras simples:** El lift (elevador) le da al brazo un séptimo movimiento: subir y bajar. Con eso llega del suelo a 2.4 m. Pero con 7 motores hay infinitas formas de llegar al mismo punto ([redundancia](#g-redundancia)), así que hay que decir cuál se prefiere: se eligió mover el brazo y usar el lift solo cuando hace falta.

Con el lift fijo el brazo cubre unos 1.66 m de altura; con él, la pinza va del suelo a 2.4 m. La cadena empieza en `base_footprint` (supone la base quieta) y contiene `vertical_lift_joint` + joint_1…6. Con 7 articulaciones para 6 restricciones hay infinitas soluciones; los pesos $`W`$ eligen. Al lift se le da $`w = 10`$ y a las demás $`w = 1`$.

Para elegir el peso se probaron 30 correcciones pequeñas (pose actual desplazada unos 5 cm al azar, desde posturas aleatorias con el lift en 0), con la cadena de `preparacion_ws`, idéntica en brazo y lift:

| Peso del lift | Resueltas | Movimiento del lift (mediana) | Máximo |
| --- | ---: | ---: | ---: |
| 3 | 26 / 30 | 4.2 cm | 24.7 cm |
| **10 (elegido)** | 24 / 30 | **2.4 cm** | 40.0 cm |
| 30 | 30 / 30 | 2.7 cm | 46.6 cm |

Las diferencias son modestas: el peso afecta sobre todo al primer intento. Con reinicios aleatorios el lift puede saltar más. Con pesos 1, 3 y 10 se resolvieron 40 de 40 poses alcanzables aleatorias, y un descenso de 30 cm con el brazo vertical se resolvió moviendo el lift −0.30 m. El lift va en el mismo controlador de trayectorias que el brazo, para que ambos se muevan sincronizados.

<a id="workspace"></a>

## 12. Espacio de trabajo y rango con el lift

> **En palabras simples:** Hasta dónde llega la pinza: el [espacio de trabajo](#g-espacio-de-trabajo). Se calculó probando cientos de miles de posturas al azar y marcando dónde quedó la pinza en cada una.

**Método (Monte Carlo):** se muestrean configuraciones uniformes dentro de los límites, se calcula $`\mathbf p = \text{FK}(\mathbf q)`$ y se toman los extremos. 60 000 muestras para el alcance al frente y 12 000 por panel en la figura. Se descartan puntos bajo el suelo.

![Tres paneles, uno por altura del lift (−0.4, 0 y +0.6 m), con nubes de puntos alcanzables por la pinza alrededor de Milo; la nube sube con el lift.](../../ros2_ws/src/andesrobot_arm/docs/figuras/fig_alcance.png)

**Figura 5.** Puntos alcanzados por el TCP, proyectados en X-Z, para tres alturas del lift. No se revisan choques: parte de cada nube cae dentro de la base o la columna.

### Rango completo con el prismático

Como la distancia hombro–TCP llega a 0.843 m en cualquier dirección, el espacio de acción es aproximadamente una **cápsula**: una esfera de ese radio alrededor del hombro, estirada a lo largo de la carrera del lift. Los extremos salen de buscar el máximo en cada dirección, no solo de muestreo aleatorio.

![Vista lateral X-Z de Milo con el contorno del espacio de acción del TCP: una cápsula de 0 a 2.456 m de alto y de −0.73 a 0.97 m en X, el hombro en tres alturas del lift separadas por la carrera de 1.0 m, y una curva punteada más pequeña para el lift fijo en 0.](img/fig_rango.png)

**Figura 6.** Espacio de acción del TCP en vista lateral. En azul lleno, el contorno exterior con el lift en todo su rango; punteado, con el lift fijo en 0. En naranja, la carrera del lift y las tres alturas del hombro. No descuenta choques: la parte que cae sobre la base y la columna no es alcanzable en la práctica. La figura es de antes de la rev. 1 del modelo: todo está 3 cm más alto que hoy (las tablas sí están al día).

| Magnitud | Valor | Cómo sale |
| --- | ---: | --- |
| Carrera del prismático | 1.000 m (−0.4 … +0.6) | límite del URDF; 150 N, 0.20 m/s (la IK usa 0.1 m/s) |
| Altura de `joint_1` | 0.527 … 1.527 m | 0.9271 + carrera |
| Altura del hombro (`joint_2`) | 0.583 … 1.583 m | 0.9831 + carrera |
| TCP en pose cero | z = 1.346 … 2.346 m | x = 0.355 m fijo |
| Distancia máx. hombro → TCP | 0.843 m | búsqueda en todas las posturas |
| Radio horizontal máx. alrededor del eje de `joint_1` | 0.848 m | 0.843 más el corrimiento del plano del brazo |
| Alcance al frente desde `base_footprint` | 0.971 m | eje de joint_1 en x = 0.1225 + 0.848 |
| Alcance hacia atrás | −0.726 m | geométrico; la columna está en el camino |
| Altura máx. del TCP | 2.426 m | 1.583 + 0.843 (la cabeza ocupa el final de la carrera: sobre +0.43 m chocan) |
| Altura mín. del TCP | suelo (0 m) | 0.583 − 0.843 < 0: el lift abajo permite llegar al suelo |
| Franja de alcance completo | 0.583 … 1.583 m | a esas alturas el radio de 0.848 m está disponible entero |
| Volumen aproximado | ≈ 4.7 m³ | cápsula de radio 0.848 m y 1.0 m de carrera, menos lo que queda bajo el suelo; sin descontar el robot |

| Lift | Hombro (z) | Alturas del TCP | Alcance horizontal máx. |
| --- | ---: | ---: | ---: |
| `−0.4 m` | 0.58 m | suelo … 1.42 m | 0.97 m |
| `0.0 m` | 0.98 m | 0.14 … 1.81 m | 0.97 m |
| `+0.6 m` | 1.58 m | 0.75 … 2.41 m | 0.97 m |
| **Combinado** |  | **suelo … 2.43 m** | **0.97 m** |

| Altura del objetivo | Alcance al frente (x máx.) | Más allá del frente del robot (x = 0.436) |
| --- | ---: | ---: |
| Suelo | 0.52 m | ~8 cm |
| 0.30 m | 0.77 m | ~33 cm |
| 0.75 m (mesa típica) | 0.89 m | ~45 cm |
| 1.00 m | 0.93 m | ~50 cm |

> **Cifras aproximadas.** El muestreo aleatorio subestima un poco los máximos (sobre todo a ras del suelo) y no considera choques ni límites reales (usa los ±π provisorios). El alcance se mide desde `base_footprint`; la base del brazo está 0.12 m más adelante. La tabla por altura del objetivo se calculó antes de la rev. 1 del modelo, con el hombro 3 cm más alto: puede variar en torno a 1 cm.

<a id="brazo-sim"></a>

## 13. El brazo en simulación

> **En palabras simples:** Cómo se mueve el brazo en el simulador ([Gazebo](#g-gazebo)): se arrastra una esfera con el mouse (o un programa manda un punto), un programa calcula la cinemática inversa y otro ([controlador](#g-controlador)) mueve los motores virtuales hasta ahí. Si el brazo no llega (porque choca), avisa.

`./sim.sh brazo` corre `arm_sim.launch.py`. Este launch procesa el xacro con `lock_arm:=false arm_control:=true` y mallas como colisión, abre la misma arena, pone a Milo, arranca los controladores solo si el spawn terminó bien y lanza los dos nodos y RViz. Desde el 18 de octubre, con `moveit:=true` (el default) arranca además `move_group` (MoveIt 2) cuando los controladores están activos, y `arm_moveit_node` reemplaza a `arm_ik_node`: cada pose de `/arm/target_pose` se planifica sin choques (figura C). Con `moveit:=false` queda la cinemática inversa propia (figura B).

```mermaid
flowchart LR
  RV["RViz<br/>marcador interactivo"] -- "/arm_target_marker/feedback" --> MK["arm_marker_node"]
  CLI["ros2 topic pub"] -- "/arm/target_pose" --> IK
  MK -- "/arm/target_pose" --> IK["arm_moveit_node (default)<br/>o arm_ik_node (moveit:=false)"]
  IK -- "MoveGroup (acción)" --> MG["move_group<br/>escena + IK + OMPL + TOTG"]
  MG -- "FollowJointTrajectory" --> AC["arm_controller<br/>lift + joint_1..6, por velocidad"]
  IK -. "FollowJointTrajectory<br/>(solo arm_ik_node)" .-> AC
  CAM["cámara de la pinza<br/>/gripper_camera/depth/points"] -- "OctoMap" --> MG
  GC["gripper_controller<br/>dos dedos, por fuerza"]
  AC --> HW["gazebo_ros2_control<br/>GazeboSystem"]
  GC --> HW
  HW --> JSB["joint_state_broadcaster"]
  JSB -- "/joint_states" --> IK
  JSB -- "/joint_states" --> MG
  JSB -- "/joint_states" --> RSP["robot_state_publisher"]
  RSP -- "/tf" --> IK
  RSP -- "/tf" --> MK
```

![Diagrama de bloques del lazo de control del brazo. Fila principal, de izquierda a derecha: objetivo (pose de la pinza), cinemática inversa (arm_ik_node), controlador (arm_controller a 100 Hz, con tolerancia de meta), actuadores (GazeboSystem en simulación, Arduino con TB6600 en el robot real, pendiente) y planta (brazo, lift y pinza). Debajo, la realimentación: los sensores de posición (joint_state_broadcaster, /joint_states) devuelven q medido al controlador y q actual a la cinemática inversa, y robot_state_publisher entrega TF. Más abajo, en naranja punteado, el lazo pendiente de la cámara de la pinza, que medirá la pose del objeto y la devolverá como nuevo objetivo. Un recuadro explica que en Gazebo el controlador manda una velocidad corregida por el error de posición, así que el lazo de posición se cierra de verdad (antes del 7 de noviembre, con mando por posición, la medida era la orden misma y un choque inclinaba la base), y que en el robot real sin encoders el lazo no cierra.](../../ros2_ws/src/andesrobot_arm/docs/figuras/fig_lazo_cerrado.png)

**Figura B.** Lazo cerrado del brazo, como corre hoy en simulación. Las flechas continuas existen; las naranjas punteadas faltan (actuadores reales, encoders, cámara). Generada con `andesrobot_arm/scripts/fig_lazo_cerrado.py`.

**Se lee así**, siguiendo los tres lazos de afuera hacia adentro:

- **Lazo de la tarea** (objetivo → IK → controlador → brazo → `/joint_states` → IK): la cinemática inversa parte de la posición *medida* de cada motor (la semilla) y usa TF para pasar el objetivo al frame de la base; el controlador devuelve si llegó o no. Se cierra una vez por objetivo.
- **Lazo de posición** (controlador → actuadores → brazo → sensores → controlador): a 100 Hz, `arm_controller` interpola la posición pedida y la compara con la medida; al final aplica las tolerancias de meta. En Gazebo este lazo se cierra sobre la propia orden: el actuador pone cada eje exactamente en `q_ref` y el sensor lee eso mismo, así que un choque no se nota (sección 21). En el robot real se cierra de verdad solo con encoders en cada eje.
- **Lazo de percepción** (brazo → cámara → detección → objetivo, pendiente): la cámara va en la pinza, así que cada movimiento cambia lo que ve; medir el objeto y volver a mandarlo como objetivo es el esquema «mirar y luego moverse» de la sección 14. Los seis lazos por separado, incluidos la IMU y el *next-best-view*, están en `docs/tecnologias/README.md`, sección 10.

### Con MoveIt 2 (el default desde el 18 de octubre)

![Diagrama de bloques del lazo de control del brazo con MoveIt 2, con la misma disposición que la figura B. En el lugar de la cinemática inversa hay un bloque verde, move_group: la escena de planificación (URDF, SRDF, estado actual, OctoMap de la cámara y la mesa), el solver de IK (KDL; pick_ik opcional, TRAC-IK no tiene paquete para Humble), el planificador OMPL que revisa choques en cada tramo y la parametrización en el tiempo (TOTG; Ruckig opcional con `suavizado:=ruckig`, sin probar); entrega una trayectoria completa al controlador. Vuelven a MoveIt el estado actual de las articulaciones, TF, el resultado de la ejecución y, desde la cámara, la nube de puntos convertida en OctoMap. En naranja punteado sigue pendiente la detección del objeto que daría el nuevo objetivo. Un recuadro resume qué cambia respecto a la figura B.](../../ros2_ws/src/andesrobot_arm/docs/figuras/fig_lazo_moveit.png)

**Figura C.** Lazo cerrado del brazo con MoveIt 2, lo que corre con `moveit:=true`: misma disposición que la figura B. Azul: igual que sin MoveIt; verde: lo que agrega MoveIt 2; naranja punteado: pendiente. Generada con `andesrobot_arm/scripts/fig_lazo_moveit.py`.

| Bloque | Sin MoveIt, `moveit:=false` (figura B) | Con MoveIt 2, el default (figura C) |
| --- | --- | --- |
| Objetivo | pose de la pinza en `/arm/target_pose` | igual; además MoveIt acepta metas en articulaciones y poses con restricciones (por ejemplo, «mantener la pinza horizontal») |
| Qué sabe del entorno | nada: la IK no conoce la base, la columna ni la mesa | la **escena de planificación**: el robot (URDF + SRDF con los pares de piezas que nunca chocan), la mesa como objeto conocido y lo que ve la cámara como **OctoMap** (celdas ocupadas) |
| Cinemática inversa | DLS propio, una pose final | KDL, dentro del planificador (pick_ik opcional con `ik:=pick_ik`, sin probar); la solución se descarta si choca |
| Camino | va directo en el espacio de articulaciones | **planificado** (OMPL, RRT-Connect): cada tramo se revisa contra la escena; se suaviza |
| Tiempo | velocidad constante, duración común | TOTG: límites de velocidad y aceleración por articulación (limitar también el tirón con Ruckig es opcional con `suavizado:=ruckig`, sin probar; haría falta para motores paso a paso) |
| Controlador | `arm_controller`, un punto | el mismo `arm_controller`, con la trayectoria completa (N puntos) por `FollowJointTrajectory` |
| Vigilancia | el nodo solo imprime el resultado | MoveIt sigue la ejecución: si el controlador no llega a tiempo o fuera de tolerancia, aborta y puede replanificar |
| Lazo de posición | sensores → controlador, 100 Hz | **igual**; sigue cerrándose sobre la orden en Gazebo y necesita encoders en el robot real |
| Cámara | solo imágenes; detección pendiente | la nube alimenta el OctoMap (obstáculos) en forma continua; ya hay un detector de la manija entrenado (sección 14), pero todavía no cierra el lazo |
| nodo cliente | `arm_ik_node` hace la IK y manda la trayectoria | `arm_moveit_node` traduce `/arm/target_pose` a la acción `MoveGroup` y publica la mesa en la escena; avisa en español por qué no se movió |

**Se lee así**, comparando con la figura B:

- **El lazo de la tarea se vuelve un lazo de planificación.** Antes de mover, `move_group` arma la escena con todo lo que puede chocar, busca un camino completo que no toque nada y le pone tiempo con rampas. Lo que sale hacia el controlador ya no es un punto final sino una trayectoria de muchos puntos.
- **El lazo de posición no cambia**: controlador, actuadores y sensores son los mismos. Por eso la limitación medida en la sección 21 sigue ahí; la diferencia es que, con la escena bien armada, el brazo no debería llegar a chocar.
- **Entra un lazo nuevo con la cámara**: la nube de puntos se convierte en OctoMap y entra a la escena, así que un obstáculo que aparece delante de la pinza bloquea los caminos que pasan por ahí. Es el mapa 3D que también necesita el *next-best-view* (`docs/tecnologias/`, sección 11).
- **La ejecución se vigila**: el resultado del controlador vuelve a MoveIt, que decide si terminó bien, aborta o replanifica.

Cómo quedó hecho (paquete `andesrobot_moveit_config`): el grupo `brazo` es la cadena `base_footprint → gripper_tcp` (7 ejes), la pinza es otro grupo; los 69 pares de piezas que no hace falta revisar los calculó `collisions_updater` de MoveIt (17 adyacentes, 51 que nunca se tocan, 1 por defecto); la IK es KDL; OMPL con RRT-Connect; TOTG pone el tiempo al 50 % de los límites. La mesa se publica como dos cajas y la nube de la cámara entra como OctoMap de 2 cm. Dos límites: la escena solo conoce los frames del robot, así que la mesa y el OctoMap van en `base_footprint` (vale mientras la base no se mueva), y los objetos que ve la cámara pasan a ser obstáculos, así que una pose que los toque se rechaza (para agarrar uno hay que quitarlo de la escena o apagar el OctoMap con `octomap:=false`). Cómo usarlo, parámetros y cómo regenerar el SRDF: `andesrobot_arm/docs/BRAZO.md`.

### Control en Gazebo

- `andesrobot.arm_control.xacro`: hardware `GazeboSystem` con mando de **velocidad** para el lift y joint_1…6 (desde el 7 de noviembre; antes, de posición) y de **esfuerzo** (fuerza) para los dos dedos.
- **Pinza por fuerza (7 de noviembre, fase 1 de P15).** En palabras simples: el servo real de la pinza empuja hasta su fuerza máxima y se frena contra el objeto, que es más rígido; con mando por posición, en cambio, Gazebo ponía el dedo donde se le pedía aunque hubiera un objeto en medio. Ahora `gripper_controller` sigue la trayectoria con un PID (solo P, $`p`$ = 10 000 N/m) cuya fuerza Gazebo recorta al tope `gripper_force` = 20 N del URDF; el dedo tiene amortiguamiento `gripper_damping` = 400 N·s/m (resuelto de forma implícita) y contacto con roce 1, rigidez $`10^5`$ N/m y amortiguamiento 100 N·s/m (en la fase 2 se subió a $`10^6`$ N/m y 300 N·s/m). El tope sale de la mecánica: el piñón de la EBG-20 (pieza 015 del CAD) tiene un radio de paso de ≈ 7 mm, y con $`F = \tau / (2r)`$ el servo MG99x (τ ≈ 0.9 N·m) daría hasta ≈ 65 N por dedo; en la simulación basta con 20 N (con roce 1 y dos dedos sostiene ≈ 4 kg). Cada dedo tiene su propio PID y se mandan los dos en espejo: con el izquierdo como *mimic* el plugin solo le copiaba la fuerza, y al abrir quedó en −11 mm en vez de −16 porque nada lo mantenía en su lugar. `scripts/prueba_pinza.py` cierra sobre cajas fijas de 10 a 45 mm: los dedos quedan a 0.05 mm del ancho y tiemblan menos de 0.05 mm (20 de 20 cierres; con el contacto rígido por defecto 3 de cada 10 cierres saltaban de 3 a 6 mm). El robot real no cambia: la EBG-20 no tiene driver.
- **Levantar un objeto suelto (7 de noviembre, fase 2 de P15).** En palabras simples: una pinza sostiene un objeto por el roce de los dedos, y el roce solo arrastra al objeto si los dedos de verdad se mueven. Con el brazo mandado por posición, `gazebo_ros2_control` lo ponía en cada paso en la posición pedida, de un salto y sin velocidad, así que al subir el lift con una caja entre los dedos la caja se quedó abajo (subió 0 mm de 50). Ahora `arm_controller` manda **velocidad**: $`v = v_\mathrm{ref} + p\,(q_\mathrm{ref} - q)`$, con $`v_\mathrm{ref}`$ la velocidad de la trayectoria y $`p`$ = 20 s⁻¹ (60 s⁻¹ el lift, que carga todo el brazo); en reposo el brazo queda a ~$`10^{-5}`$ rad de su objetivo y el lift a 0.3 mm. Por ejemplo, si el lift quedó 1 mm abajo, el controlador le suma 60 · 0.001 = 0.06 m/s hacia arriba hasta corregirlo. Segundo hallazgo: si se manda «cerrar del todo», los dos dedos empujan con el tope de 20 N, nada los centra y la caja se va de lado (3.8 mm en 10 s con 1 kg); mandando cada dedo 2 mm más adentro que el ancho, cada uno empuja $`p \cdot 2`$ mm = 20 N y si la caja se corre, el de un lado empuja más y la devuelve (en la pinza real lo hace el piñón). El contacto de los dedos se endureció a $`10^6`$ N/m (con $`10^5`$ la caja se «arrastraba» hacia abajo, 1.2 mm en 10 s con 0.5 kg). `scripts/prueba_levantar.py` apoya una caja suelta de 30 mm en un pedestal entre los dedos, cierra, sube 5 cm y mide 10 s: de 0.1 a 0.5 kg la caja sube con la pinza y se corre 0.05–0.4 mm (8 de 8); con 1 kg resbala 2–3 mm al arrancar la subida. La prueba de humo pasa completa con MoveIt y sin él. Falta en esta fase: el plumón o el tenedor con colisión de piezas convexas.
- **Agarrar un objeto con la cámara (7 de noviembre, fase 5 de P15).** En palabras simples: se le da a Milo el nombre de un objeto (`ros2 run andesrobot_arm agarre_node tenedor`), la cámara lo busca en la mesa, y el brazo baja desde arriba, lo aprieta, lo levanta y se recoge con el objeto en la mano. Lo hacen dos nodos: `objeto_node` **ve** y `agarre_node` **mueve** (arranca al primero si no está corriendo). La visión lanza una grilla de 15 × 15 rayos por la caja que da [YOLO](#g-yolo) y los sigue hasta la imagen de profundidad: salen puntos 3D de la mesa y del objeto. La mesa es la altura donde más puntos se juntan; lo que queda más de 4 mm arriba es el objeto. Con [PCA](#g-pca) se saca su eje largo, y de lo que ocupa a lo largo de ese eje y cruzado a él, el largo, el ancho y el centro. La pinza baja vertical con los dedos cruzados al eje largo, para apretar el lado angosto. Ejemplo con el tenedor: la visión midió 168 × 21 mm y 14 mm de alto (su caja de colisión mide 198 × 27 × 16) y ubicó su centro a 1 cm del real; la mesa salió a 0.720 m. Las puntas de los dedos sobresalen 20.4 mm más allá del TCP, así que el TCP baja hasta 0.720 + 0.0204 + 0.005 = 0.745 m (puntas 5 mm sobre la mesa). Cada dedo se manda 2 mm más adentro del ancho medido; los dedos se frenaron a 27.1 mm, prueba de que había objeto. Después el objeto se une a la pinza en la escena de MoveIt, sube 10 cm en línea recta y el brazo se retrae. Resultado: 3 de 3 con el tenedor (una partiendo con la pinza baja junto a la mesa: primero sube y se recoge, porque yendo a la vista desde ahí el brazo llegó a lanzar el tenedor al aire); con la taza la encuentra (81 mm de ancho) y avisa que no cabe. Si los dedos quedan abiertos del todo, avisa que la pinza no cerró (antes eso pasaba por agarre). Cuatro arreglos más en el camino: la vista que apuntaba al objeto dejaba que la pinza lo tapara (ahora apunta 6 cm antes); el centro por mediana se corría 2.3 cm hacia la cámara y el tenedor colgaba inclinado 29° (ahora, punto medio de la extensión: ≤ 8°); la conversión de matriz a cuaternión sacaba mal los signos en giros de 180° (corregida; afectaba también a `manija_node` y `objeto_node`); y la tolerancia de velocidad de `arm_controller` (0.01 rad/s) hacía abortar toda trayectoria con el brazo por velocidad, aunque llegara (ahora 0.1). Límites: solo objetos de hasta 45 mm de ancho, y de los que caben el modelo solo reconoce el tenedor en la simulación (P14); las vistas están pensadas para un objeto en (0.80, 0). Detalles en `andesrobot_arm/docs/BRAZO.md`.
- **Trasladar la pinza sin girarla (13 de noviembre).** En palabras simples: cuando Milo lleva algo en la mano, por ejemplo una taza, la pinza tiene que moverse de un punto a otro sin inclinarse, o el contenido se cae. MoveIt, si nadie le dice nada, busca *cualquier* camino sin choques, y en el camino puede girar la muñeca: medido con la pinza hacia abajo, en traslaciones de 29 a 69 cm la pinza giró 110-180° a medio camino en 6 de 6 movimientos (llegaba bien orientada, pero el objeto se habría volcado). Ahora `arm_moveit_node` tiene la opción `mantener_orientacion`: cada meta nueva es solo una **traslación**, con la orientación que la pinza ya tiene, y se hace en **línea recta** (camino cartesiano de MoveIt, sin choques), donde la orientación no cambia nada. Además se limita cuánto puede girar cada articulación entre dos puntos seguidos del camino (0.3 rad cada 5 mm): sin ese límite, una recta le dio media vuelta a la muñeca entre dos puntos. Resultado: 6 de 6 traslaciones en línea recta, con 2.3° de giro como máximo. Si la recta choca o sale del alcance, el brazo no se mueve y lo avisa. `agarre_node` usa lo mismo al retraer el brazo con el objeto agarrado (tenedor: OK). La otra forma que trae MoveIt, pedirle a OMPL que respete la orientación en todo el camino, falló 4 de 6 veces y quedó apagada (`respaldo_ompl`). Detalles en `andesrobot_arm/docs/BRAZO.md`.
- **Modelo rev. 1 del equipo de estructura (8 de noviembre).** En palabras simples: el robot ahora tiene en el modelo su estructura real (perfiles, baterías, electrónica, cabeza) y el brazo quedó 3 cm más bajo porque va atornillado directo al carro, sin la base redonda impresa. `andesrobot_description` se reemplazó por la versión del equipo (las mallas y los xacros del brazo, la pinza y la cámara son los mismos). Se regeneraron desde cero los pares del SRDF (50; ahora entran la cabeza y la caja trasera), las figuras de la sección 4 y la prueba de la pose cero (TCP a 0.819 m de la base del brazo en vez de 0.856). Todo se volvió a probar sin cambiar ninguna pose: la prueba de humo pasa completa, `agarre_node tenedor` agarró, levantó y retrajo al primer intento (dedos frenados a 27.0 mm), y `manija_node acercar:=true` dejó la pinza a 0.050 m del punto de agarre (medido por el nodo) desde la pose de inicio de siempre. Queda un hueco: MoveIt no revisa el choque de `link_3_1` con la cabeza (P16).
- **Modelo de objetos nuevo y freno de las ruedas (9 de noviembre).** En palabras simples: el equipo entrenó otra vez el detector de objetos ([YOLO](#g-yolo)) con más fotos; con una RealSense real reconoce 17 de los 21 objetos que probaron. Tiene las mismas 27 clases, así que basta con cambiar el archivo `best.pt`: nada del código cambia. En la simulación reconoce 9 de los 26 objetos de la mesa (el anterior, 3): las tazas, los bowls, la manzana, el plato, el Rubik, el martillo y apenas la cuchara; todavía ve la pinza como `plate`. Para probarlo hubo que arreglar antes otra cosa: con el robot rev. 1, más pesado, las ruedas (que el plugin de Gazebo frena con a lo más 5 N·m) dejaban que la base avanzara unos 2 mm por cada movimiento del brazo, y en una evaluación de 26 objetos Milo terminaba chocando con la mesa. Medido sin ROS con `scripts/deriva_base/`: 58.5 mm en 30 movimientos con 5 N·m y 0.1 mm con 100 N·m; `arm_sim.launch.py` sube el freno a 100 N·m solo en la simulación del brazo (el modelo del equipo queda igual, porque al manejar la base 5 N·m evita que se levante de adelante). Para revisar todo junto con el equipo quedó `scripts/prueba_objetos.sh`: una simulación limpia por prueba y una línea OK/FALLO por prueba. Resultado: la pinza llega frente a la taza (2 de 2) y agarra el tenedor (2 de 4); la cuchara y el martillo se encuentran pero el agarre falla en la bajada (P15). Detalle en `docs/prueba_desde_cero.md`, paso 10. El equipo mandó además 4 objetos 3D de su propia escena de prueba (lata de Red Bull, Pringles, tarjeta y bolsa), que quedaron en el catálogo: el modelo los reconoce los cuatro (confianza 0.6–0.9) y a ninguno de los nuestros de esas mismas clases, probablemente porque se entrenó con fotos de ellos. Con eso la clase `redbull_can` ya tiene objeto en la simulación; siguen faltando `colgate_box`, `key` y `drink`. Comparación en `andesrobot_arm/docs/BRAZO.md`.
- Con `arm_control:=true`, el plugin de joint states de Gazebo publica solo las ruedas; el brazo lo publica únicamente `joint_state_broadcaster`.
- `arm_controllers.yaml` (100 Hz): `arm_controller` con el lift + joint_1…6 (acepta metas parciales) y `gripper_controller`. El `arm_controller` tiene **tolerancias de meta**: si al terminar la trayectoria (con 1 s de margen) una articulación quedó a más de 0.02 rad de su objetivo, o el lift a más de 5 mm, aborta, y `arm_ik_node` avisa «el brazo no llegó… ¿chocó con algo?». Ojo: en Gazebo eso solo pasa si la física logra frenar el brazo, y con el mando por posición casi nunca lo lograba (sección 21, prueba del 17 de octubre); con el mando por velocidad no se volvió a medir. La pinza no tiene tolerancia a propósito: al agarrar un objeto, los dedos quedan frenados antes de llegar.
- El launch quita los comentarios XML del URDF: `gazebo_ros2_control` en Humble no logra leerlo si los tiene, y el controller_manager nunca arranca.

### Nodo `arm_ik_node`

Recibe `geometry_msgs/PoseStamped` en `/arm/target_pose`, en cualquier frame de TF. La transforma al frame base de la cadena, resuelve la IK desde la posición actual (`/joint_states`) y manda una trayectoria de un punto a `/arm_controller/follow_joint_trajectory`. La duración la marca la articulación más lenta:

```math
T = \max\!\left(T_{\min},\ \max_i \frac{\lvert q_i^{\text{nuevo}} - q_i^{\text{actual}} \rvert}{v_i}\right), \qquad v_{\text{brazo}} = 0.5\ \text{rad/s},\ \ v_{\text{lift}} = 0.1\ \text{m/s},\ \ T_{\min} = 1\ \text{s}
```

**Se lee así:** cuánto dura un movimiento. Se calcula cuánto tardaría cada motor yendo a su velocidad máxima (distancia ÷ velocidad) y se toma el más lento, con un mínimo de 1 s. Así todos los motores llegan al mismo tiempo y nadie supera su velocidad.

**Ejemplo:** si joint_1 debe girar 1.0 rad (a 0.5 rad/s tarda 2 s) y el lift subir 5 cm (a 0.1 m/s tarda 0.5 s), el movimiento dura 2 s y el lift va más lento de lo que podría.

| Parámetro | Por defecto | Qué hace |
| --- | ---: | --- |
| `use_lift` | true | false = IK de 6 ejes en `arm_base_link_1`, el lift no se mueve |
| `lift_weight` | 10.0 | peso $`w`$ del lift en la IK |
| `position_only` | false | ignora la orientación del objetivo |
| `max_joint_velocity / max_lift_velocity` | 0.5 rad/s / 0.1 m/s | velocidades para calcular la duración |
| `min_duration` | 1.0 s | duración mínima de cada movimiento |

### Nodo `arm_marker_node`

Crea un marcador interactivo sobre `gripper_tcp`, con flechas para mover y anillos para girar en X, Y y Z. Al soltar el mouse publica la pose en `/arm/target_pose`, en `base_footprint` (así el marcador no sube y baja con el lift). Con clic derecho: “Enviar objetivo” y “Volver a la pinza”. La pinza no pasa por la IK: se manda directo a `gripper_controller`.

<a id="camara"></a>

## 14. Cámara de profundidad en la pinza

> **En palabras simples:** La pinza lleva una [cámara de profundidad](#g-camara-de-profundidad), que además de la foto mide la distancia a cada punto. Sirve para encontrar el objeto a tomar. En el simulador se agregó una cámara virtual con las mismas características y los mismos nombres de canales que la real.

La pinza lleva una **Orbbec Gemini Plus**, una cámara 3D de luz estructurada binocular: un proyector infrarrojo dibuja un patrón de puntos, dos cámaras infrarrojas lo ven desde posiciones distintas y un chip de la cámara (MX6000) calcula la profundidad. Trae además una cámara a color. Está **implementada en la simulación del brazo** y probada en Gazebo; la cámara real todavía no se conecta.

### La cámara

| Especificación (ficha y plano en `docs/hardware/`) | Valor |
| --- | --- |
| Profundidad | 0.25 – 2.5 m · 640×400 (hasta 1280×800) · FOV 67.9° × 45.3° · precisión 5 mm a 1 m |
| Color | 640×480 (hasta 1920×1080) · FOV 71° × 56.7° |
| Cuerpo | 76 × 31 × 16 mm, soporte metálico con bisagra, 0.122 kg, USB 3.0 |
| Lentes (desde el centro del cuerpo) | IR izquierda +19.9 mm (referencia de la profundidad) · RGB +9.1 mm · IR derecha −21.3 mm |

### Montaje en el modelo

Todo está en `andesrobot_description/urdf/andesrobot.gripper_camera.xacro`, que se incluye con el argumento `gripper_camera:=true` (apagado por defecto: la simulación de mapeo no cambia). `./sim.sh brazo` lo activa.

- **Malla:** el modelo STEP propio de la cámara (cuerpo + placa del soporte), convertido a `meshes/orbbec_gemini_plus.stl` con FreeCAD. En el STEP las lentes miran a +Z; el `origin` del visual lo gira a la convención de ROS.
- **Soporte (desde el 7 de noviembre):** una pieza en L atornillada a la tapa trasera del eje 6 (la carcasa del motor de joint_6, que es parte de `link_5_1`) sube por encima de la carcasa; arriba va la bisagra, y la cámara gira en ella y queda inclinada 20° hacia abajo (`gripper_camera_tilt`), mirando hacia donde apunta la pinza. Queda 16 cm detrás de la punta de la pinza y 10 cm por encima. Antes iba sobre la cara superior de la pinza (`link_6_1`). La L es un diseño estimado (aluminio de 3 mm): todavía no está fabricada. La bisagra se modeló como un cilindro y una placa, porque el STEP no la incluye.
- **Masa:** 0.122 kg en el cuerpo y 0.04 kg en la L (estimado), que Gazebo suma a `link_5_1`.
- **Frames:** `gripper_camera_mount`, `gripper_camera_link` (cuerpo), y por cada lente `gripper_camera_{color,depth,ir}_frame` (X adelante, donde va el sensor de Gazebo) y su `_optical_frame` (Z adelante, X derecha, Y abajo: el `frame_id` de los mensajes).

### Canales

Tres sensores de Gazebo con el plugin `libgazebo_ros_camera.so`. Los topics tienen los mismos nombres que el driver real `OrbbecSDK_ROS2` lanzado con `camera_name:=gripper_camera`, así el mismo código sirve en simulación y en el robot. El sensor de profundidad nombra sus topics `depth/depth/…`; unos `<remapping>` los dejan como en el driver.

| Topic | Sensor de Gazebo | Simulación | Cámara real |
| --- | --- | --- | --- |
| `/gripper_camera/color/image_raw` | camera | 640×480 `rgb8`, FOV 71° | igual (MJPG → rgb8) |
| `/gripper_camera/depth/image_raw` | depth | 640×400 `32FC1` en metros, 0.25–2.5 m | `16UC1` en milímetros |
| `/gripper_camera/depth/points` | depth | nube con color, en el frame óptico de profundidad | igual (`enable_point_cloud`) |
| `/gripper_camera/ir/image_raw` | camera `L8` | 640×400 `mono8` | 16 bits, con el patrón de puntos del proyector |

Cada uno trae su `camera_info`. Los cuatro van a 15 Hz (`gripper_camera_rate`; la real llega a 30). Gazebo publica además `/gripper_camera/depth/color_sim/*`, la imagen a color que ve el sensor de profundidad; no existe en la cámara real.

### Prueba en Gazebo

`arm_sim.launch.py` pone una mesa con un cubo, un cilindro y una caja frente a Milo (`worlds/mesa_prueba.sdf`, argumento `mesa`). Con la pinza en (0.50, 0, 1.40) m apuntando 45° hacia abajo, `capturar_camara` guardó una imagen de cada canal:

![Tres imágenes de la misma escena desde la cámara de la pinza: a color, la mesa café con una caja azul, un cilindro verde y un cubo rojo, y abajo los dos dedos blancos; en profundidad, los objetos más claros que la mesa y los dedos en negro; en infrarrojo, la misma escena en grises.](img/fig_camara_canales.jpg)

**Figura 7.** Los tres canales de imagen en la simulación. En profundidad, los dedos salen negros (sin dato) porque están a menos de 0.25 m, igual que en la cámara real. La caja azul está a +Y (izquierda del robot) y aparece a la izquierda: la imagen no está espejada.

| Resultado | Valor |
| --- | --- |
| Frecuencia de los 4 canales (pedida 15 Hz) | 14.9 Hz |
| Profundidad | 95 % de píxeles válidos, de 0.72 a 2.04 m |
| Nube | 241 975 puntos con color |
| Óptico de profundidad con la pinza en (0.50, 0, 1.40) | (0.502, 0.020, 1.483) m: 8.3 cm sobre el TCP |

> **La cámara no ve el agarre final.** Mide desde 0.25 m y los dedos quedan a unos 9 cm. El uso correcto es en dos fases: desde una pose previa (0.3 m o más del objeto) se mide su posición, y después el brazo se acerca y cierra sin ver. `arm_ik_node` acepta poses en cualquier frame, pero usa la TF más reciente: conviene transformar la pose del objeto a `base_footprint` con la TF del instante de la imagen antes de mandarla.

### Limitación: rango mínimo de la profundidad

La profundidad de la Gemini Plus solo mide entre **0.25 y 2.5 m** desde el lente. En Gazebo el plugin del sensor corta en el mismo rango (`min_depth` 0.25 y `max_depth` 2.5 en `andesrobot.gripper_camera.xacro`), así que se comporta igual que la cámara real:

| Distancia al lente | Imagen de profundidad | Nube de puntos |
| --- | --- | --- |
| menos de 0.25 m | sin dato (0 en la real; NaN o inf en la simulación, negro en RViz) | sin puntos |
| 0.25 – 2.5 m | distancia medida (precisión 5 mm a 1 m en la real) | puntos con color |
| más de 2.5 m | sin dato | sin puntos |

Consecuencias para el brazo:

- **Los dedos nunca aparecen en la profundidad:** quedan a unos 9 cm del lente. Tampoco un objeto ya dentro de la pinza.
- **Hay que medir desde lejos:** el objeto debe quedar a 0.25 m o más del lente (en la práctica 0.3–0.6 m, donde el error es menor). Luego el brazo se acerca y cierra sin ver (las dos fases de arriba).
- **El color y el infrarrojo sí ven de cerca:** sirven para confirmar que el objeto sigue entre los dedos, pero no dan distancia.
- **Un hueco no es un objeto lejano:** el código que use la nube debe descartar los píxeles sin dato (0 o NaN), no tratarlos como «nada adelante».

### Cómo hacer realista la profundidad

Gazebo calcula la profundidad como una imagen renderizada: **perfecta**, sin ruido, sin huecos y con el mismo error a 0.3 que a 2.5 m. La cámara real se equivoca de formas que dependen de su principio de medida, y un detector probado solo con datos perfectos puede fallar con los reales. Estos son los efectos más importantes, en orden de impacto, y cómo reproducir cada uno.

### 1 · Ruido que crece con la distancia al cuadrado

```math
Z = \frac{f\,B}{d}, \qquad \sigma_Z = \frac{Z^2}{f\,B}\,\sigma_d, \qquad f = \frac{W/2}{\tan(\text{FOV}_h/2)} = \frac{320}{\tan 33.95^\circ} = 475.6\ \text{px}
```

La cámara mide la disparidad $`d`$ entre las dos imágenes IR, separadas $`B`$ = 41 mm (medido en el plano), y de ahí calcula $`Z`$. Con la precisión de la ficha (5 mm a 1 m) el error de disparidad es $`\sigma_d = 0.005 \cdot f B = 0.0975`$ px. Ese error fijo en píxeles es lo que hace crecer el error en metros con $`Z^2`$.

**Se lee así:** la cámara tiene dos «ojos» infrarrojos separados $`B`$ = 4.1 cm. Un mismo punto se ve corrido $`d`$ píxeles entre los dos (la [disparidad](#g-disparidad)); mientras más cerca está, más se corre. La distancia es $`Z = f B / d`$. El error al medir $`d`$ es siempre parecido (una décima de píxel), pero su efecto en metros crece con la distancia al cuadrado.

- $`f`$: «distancia focal» en píxeles, sale del ancho de la imagen y del ángulo de visión.
- $`\sigma`$: el error típico (desviación estándar).

**Ejemplo:** $`f B`$ = 475.6 × 0.041 = 19.5. Un objeto a 1 m se ve corrido 19.5 px; a 2 m, 9.75 px. Medido a 2 m, el error esperado es 2² / 19.5 × 0.0975 ≈ 0.02 m = 2 cm; a 1 m, 5 mm.

| Distancia | 0.25 m | 0.5 m | 1.0 m | 1.5 m | 2.5 m |
| --- | ---: | ---: | ---: | ---: | ---: |
| Error esperado $`\sigma_Z`$ | 0.3 mm | 1.3 mm | 5 mm | 11 mm | 31 mm |

**Cómo:** pasar cada píxel a disparidad, sumarle ruido gaussiano de σ = 0.0975 px y volver a profundidad. Así el ruido sale con la forma correcta sin ajustar nada a mano. Después redondear a milímetros y publicar como `16UC1`, igual que la real.

### 2 · Sombras del proyector junto a los bordes

```math
w \approx f\,b_p \left( \frac{1}{Z_{\text{cerca}}} - \frac{1}{Z_{\text{lejos}}} \right)
```

El proyector (al centro de la cámara) y la cámara IR de profundidad (a $`b_p`$ ≈ 21 mm) ven la escena desde lugares distintos. Al lado de cada objeto queda una franja que la cámara ve pero el proyector no ilumina: ahí no hay profundidad. Ejemplo: un objeto a 0.6 m delante del suelo a 1.4 m deja una franja sin dato de unos 9.5 píxeles de ancho, siempre del mismo lado.

**Se lee así:** ancho, en píxeles, de la «sombra» sin datos que deja un objeto cercano delante de uno lejano. Aparece porque el proyector de puntos y la cámara están en lugares un poco distintos, como la sombra de una mano bajo una lámpara que no está justo encima.

**Ejemplo:** objeto a 0.6 m sobre el suelo a 1.4 m: 475.6 × 0.021 × (1/0.6 − 1/1.4) ≈ 9.5 píxeles sin dato junto al borde del objeto.

**Cómo:** por cada fila de la imagen, proyectar cada píxel al punto de vista del proyector (correrlo $`f\,b_p/Z`$ píxeles) y marcar como inválidos los que quedan tapados por un píxel más cercano. Es un z-buffer de una dimensión, rápido con numpy.

### 3 · Huecos por material, ángulo y bordes

- **Superficies oscuras, brillantes o transparentes** casi no devuelven el patrón IR: quedan sin dato. Como `depth/color_sim` ve desde la misma posición que la profundidad, sirve para decidir píxel a píxel: si el color es muy oscuro, aumentar la probabilidad de hueco.
- **Ángulos rasantes:** con la normal de la superficie (sale del gradiente de la profundidad) a más de unos 70° del rayo, el patrón se estira y se pierde.
- **Bordes:** en los saltos de profundidad la real da píxeles intermedios («flying pixels») o, con su filtro `enable_soft_filter`, los borra. Invalidar 1–2 píxeles alrededor de cada salto grande imita eso último.

### 4 · Infrarrojo con el patrón del proyector

La imagen IR real muestra el patrón de puntos del proyector sobre la escena, y su brillo cae con la distancia. **Cómo:** un patrón fijo de puntos aleatorios definido desde el proyector, desplazado en cada píxel según su profundidad (la misma $`f\,b_p/Z`$), multiplicado sobre la imagen IR de Gazebo y atenuado con $`1/Z^2`$. Además se vuelve una imagen de 16 bits.

### 5 · Color, tiempos y montaje

- **Distorsión del lente:** Gazebo admite `<distortion>` (k1, k2, k3, p1, p2) en el sensor. Los valores salen de calibrar la cámara real con `camera_calibration`.
- **Retardo:** la real entrega cada imagen unas decenas de milisegundos después de tomarla. Un retardo configurable en el nodo prueba que el código use el `stamp` del mensaje y no la hora de llegada.
- **Error de montaje:** el soporte real no queda exactamente donde dice el URDF. Sumar un error pequeño al azar (unos milímetros y 1–2°) a `gripper_camera_tilt_joint` en algunas pruebas muestra cuánto afecta al agarre, y si hace falta una calibración mano-ojo.

### Implementación propuesta

```mermaid
flowchart LR
  GZ["Gazebo<br/>profundidad ideal"] -- "/gripper_camera/ideal/depth<br/>/ideal/ir · /depth/color_sim" --> RN["gemini_realista<br/>(nodo nuevo)"]
  RN -- "/gripper_camera/depth/image_raw (16UC1)<br/>/depth/points · /ir/image_raw" --> APP["detector, capturar_camara,<br/>RViz"]
  REAL["Gemini Plus real<br/>OrbbecSDK_ROS2"] -- "mismos topics" --> APP
```

1. Los plugins de Gazebo publican en `/gripper_camera/ideal/…`.
2. Un nodo nuevo, `gemini_realista`, aplica los efectos 1 a 4 y publica con los nombres del driver real. Un argumento del launch (`camara_realista`) elige entre las imágenes ideales y las realistas.
3. Cada efecto tiene sus parámetros con los valores de arriba como punto de partida.
4. **Ajustarlos con la cámara real:** capturar con `capturar_camara` una pared plana a 0.3, 0.6, 1.0, 1.5 y 2.0 m, y una escena con objetos. Medir el error en cada distancia, el porcentaje de huecos y el ancho de las sombras, y repetir lo mismo en Gazebo hasta que coincidan.

**Si la cámara se usa para detectar objetos**, además del realismo del sensor conviene variar la escena en cada prueba: posición y orientación de los objetos, colores y texturas, iluminación y objetos que distraigan. Un detector que solo vio el cubo rojo siempre en el mismo lugar no sirve en el robot real. Esto ya se hace con la puerta de prueba (ver «Detectar la manija», más abajo); la mesa podría hacerlo igual.

### Usarla

```bash
./sim.sh brazo                      # terminal 1: cámara y mesa activadas
./sim.sh shell                      # terminal 2
ros2 topic pub --once /arm/target_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: base_footprint}, pose: {position: {x: 0.5, y: 0.0, z: 1.4},
    orientation: {x: 0.3827, y: 0.0, z: 0.9239, w: 0.0}}}"
ros2 run andesrobot_arm capturar_camara   # -> ~/milo_ws/ros2_ws/capturas/<fecha>/
```

Deja `color.png`, `ir.png`, `profundidad_mm.png` (16 bits en mm, como la real), `profundidad_vista.png`, `nube.ply` y `resumen.txt`. Los topics son parámetros, así sirve igual con la cámara real. En RViz están los paneles *Camara color / profundidad / infrarrojo* y la nube de puntos; sin la cámara (`camara:=false`) esos paneles quedan vacíos.

<a id="manija"></a>

### Detectar la manija de una puerta (desafío en curso)

> **En palabras simples:** Uno de los desafíos de Milo es abrir una puerta: encontrar la manija con la cámara, llevar la pinza hasta ella y empujar. Para «encontrar la manija» se usa una red neuronal ([YOLO](#g-yolo)) que, mirando una foto, marca dónde está la manija y tres puntos sobre ella. Las redes ya entrenadas con fotos de internet no reconocieron la manija simulada, así que hubo que enseñarle una propia. En vez de marcar a mano cientos de fotos, el simulador las marca solo, porque sabe exactamente dónde está la manija; y para que no aprenda una sola puerta, cada pocas fotos le cambia los colores, la luz y las medidas. Resultado: en puertas simuladas que nunca vio la encuentra siempre, con un error de 2 a 3 píxeles. Falta probarla con una puerta real.

**La puerta de prueba** (`ros2 launch andesrobot_arm arm_sim.launch.py puerta:=true`, archivo `worlds/puerta_prueba.sdf`) va en lugar de la mesa: hoja de 0.90 × 2.00 m a 0.80 m frente a Milo, que se abre **empujando** (alejándose del robot), con bisagra a la izquierda y manija de palanca a la derecha a 1 m de altura. La hoja y la manija tienen resortes, como una puerta real con cierrapuertas, y el simulador publica sus ángulos verdaderos en `/puerta/joint_states` para medir los experimentos. Por ahora solo se empuja: tirar y el pestillo quedan para después.

**Por qué entrenar un modelo propio.** Se probaron dos detectores ya entrenados (19 de octubre): YOLOE, al que se le escribe qué buscar («door handle»), y YOLOv8 entrenado con Open Images, que trae la clase «manija de puerta». Los dos recortan bien la zona de la manija, pero la confunden con otra cosa (una pinza de robot, un avión) con confianza menor a 6 %. La puerta simulada, de colores planos, es muy distinta de las fotos con que se entrenaron.

**Imágenes que se etiquetan solas.** `scripts/generar_dataset_manija.py` mueve la pinza (con MoveIt) a vistas al azar alrededor de la manija (de 0.35 a 0.8 m, hasta 40° a los lados y de −15° a +45° en altura) y saca una foto. Como el simulador conoce la forma de la manija, el ángulo de la bisagra y dónde está la cámara (TF), proyecta la manija sobre la foto con la misma matriz de la cámara de la sección 14 y escribe tres [etiquetas](#g-dataset): la caja que la encierra, su contorno (máscara) y tres [keypoints](#g-keypoint): **eje** (centro de la roseta, donde gira), **agarre** (a 7 cm sobre la palanca, donde cerrar la pinza) y **punta**. Con eje → punta se sabe hacia dónde apunta la palanca y, por lo tanto, hacia dónde bajarla.

**Variar la escena** ([domain randomization](#g-domain-randomization)). Si todas las fotos muestran la misma puerta café con la misma luz, el modelo aprende *esa* puerta. Por eso, cada 5 fotos el generador cambia la puerta por una variante al azar: colores y texturas (madera, ladrillo, pintura), manija plateada, dorada, negra o blanca, largo de la palanca entre 10 y 14 cm, una luz extra, y la hoja entreabierta o la manija bajada.

![Ocho imágenes generadas, cada una con una variante distinta de la puerta. Sobre cada foto, la etiqueta que escribió el simulador: el contorno de la manija en verde, la caja en amarillo y los tres puntos (eje en rojo, agarre en azul, punta en magenta). Abajo se ven los dedos de la pinza y, en dos fotos, el propio brazo de Milo.](img/fig_manija_etiquetas.jpg)

**Figura 8.** Imágenes del generador con sus etiquetas automáticas. Cada una es una variante distinta de la puerta.

**Entrenamiento.** `scripts/entrenar_manija.py` [afina](#g-afinar) `yolov8s-pose` (una red que entrega la caja y los keypoints) a partir de los pesos entrenados con COCO. Con 267 fotos de entrenamiento y 60 de validación (generadas con otra semilla, o sea **puertas que el modelo nunca vio**), 100 pasadas tardaron 6 minutos en la GPU del PC (RTX 3070):

| Medida | Resultado |
| --- | --- |
| Manijas encontradas | 60 de 60 |
| [mAP50](#g-map) de la caja / de los keypoints | 0.995 / 0.995 |
| Error de los keypoints (imagen de 640 × 480) | 2 a 3 píxeles de media; el peor, 9.5 píxeles |
| Tiempo por imagen | 12 ms (unas 80 imágenes por segundo) |

![Predicciones del modelo sobre ocho fotos de validación: una caja azul con la palabra manija y la confianza (0.9 a 1.0), y los tres puntos encontrados sobre la palanca.](img/fig_manija_prediccion.jpg)

**Figura 9.** Lo que predice el modelo en fotos de validación (puertas que no vio al entrenar).

**Cuidado al leer estos números:** miden simulación contra simulación. Una puerta real tiene reflejos, sombras, desenfoque y fondos que el simulador no tiene; el siguiente paso es fotografiar una puerta real (30 a 50 fotos), medir ahí y, si hace falta, sumarlas al entrenamiento.

**Un hallazgo de la simulación: la base resbala.** Cada movimiento del brazo hace retroceder la base cerca de 1 mm en Gazebo, aunque el brazo no toque nada. La causa se encontró el 5 de noviembre (`andesrobot_arm/scripts/deriva_base/`): las ruedas no patinan, **ruedan**. El «freno» de las ruedas en la simulación es un motor que pide velocidad 0, y el solver de Gazebo (ODE, 50 iteraciones por paso) no lo cumple del todo bajo el peso del brazo: queda una velocidad residual mínima que, sumada en miles de pasos, corre la base, incluso con el brazo quieto. Con 200 iteraciones la deriva pasó de 10.2 mm a 0.3 mm en 30 movimientos; el torque de las ruedas, la fricción y la suavidad del brazo no cambiaron nada. Desde entonces los dos mundos usan 200 iteraciones. En una corrida de 300 fotos la base terminó 41 cm atrás y girada 24°, y el brazo ya no alcanzaba la manija. Las etiquetas seguían correctas, porque se calculan con la posición del momento, pero se perdía tiempo. El generador ahora mueve el brazo con menos aceleración, no intenta vistas pegadas a la puerta y se detiene si la base se corrió más de 15 cm. Para abrir la puerta de verdad importa más: la fuerza que haga el brazo al empujar también puede mover la base.

**Avance (30 de octubre):** ya hay un nodo `manija_node` que detecta la manija en vivo y la ubica en 3D con la profundidad (o con el plano de la puerta cuando la manija brillante la hace fallar), y la geometría para la pose previa y el arco de la palanca (`andesrobot_arm/manija.py`, con pruebas sobre una puerta sintética). **El nodo no se ha probado en la simulación.** Falta probarlo, ejecutar el movimiento y el detector con fotos reales.

**Avance (5 de noviembre):** con `acercar:=true`, `manija_node` lleva la pinza hasta la manija en dos tramos: con la manija vista de forma estable va a 30 cm de ella (donde la profundidad todavía mide), la vuelve a detectar desde ahí y avanza a ciegas hasta 5 cm. En cada detección calcula cuánto le falta al efector final (`gripper_tcp`): la distancia total y cuánto avanzar en la dirección en que apunta la pinza y cuánto corregir de lado y en altura (`/arm/manija/distancia`). Se probó de punta a punta sin Gazebo (`scripts/probar_manija_sin_gazebo.py`: brazo ideal, puerta plana, keypoints verdaderos con 1 píxel de ruido): la pinza queda a 0.050 m y la manija estimada a 0.3 mm de la verdadera. Esa prueba mostró que, como la palanca es delgada, el rayo de un keypoint puede pasar al lado y medir la hoja de detrás: la pinza habría avanzado 5 cm de más, hasta tocar la manija. Ahora un keypoint que cae sobre la hoja se corrige con el plano de la manija. Falta probarlo en Gazebo con MoveIt y el modelo real.

**Avance (7 de noviembre):** la cámara se movió detrás de la muñeca (ver «Montaje en el modelo») y el acercamiento a la manija se probó por primera vez en la simulación completa (Gazebo, MoveIt y el modelo YOLO): la pinza terminó a 6.3 cm del punto de agarre, cuando el nodo creía haber quedado a 5.0 cm; la manija detectada estaba 1.3 cm más cerca de lo que está. Dos efectos del nuevo lugar: la pinza tapa el tercio de abajo de la imagen, y como la cámara ya no gira con la última articulación (joint_6), el brazo podía llegar a la misma pose con la imagen de cabeza; ahora se le pide a MoveIt que joint_6 quede a menos de 90° de cero. El mismo día empezó el plan para agarrar objetos (P15): su primera fase dejó la pinza simulada mandada por fuerza, como la real, y la segunda levantó una caja suelta de hasta 0.5 kg sin que resbale, para lo que el brazo pasó a mandarse por velocidad (sección 13, «Control en Gazebo»). Al final del día, `ros2 run andesrobot_arm agarre_node tenedor` encontró el tenedor con la cámara, lo agarró desde arriba, lo levantó y retrajo el brazo (3 de 3).

**Cómo sigue** (el plan acordado): con la profundidad, que funciona de 0.25 m hacia afuera, fijar la posición 3D de la manija mientras se acerca; cuando la cámara queda demasiado cerca y la profundidad se pierde, seguir guiando la pinza solo con la imagen a color y los keypoints ([control visual](#g-control-visual)); y por último bajar la manija y empujar. El control de fuerza (impedancia) y la IMU de la pinza quedan para después de saber si esto funciona.

<a id="aplicaciones"></a>

## 15. Dónde se usan estos métodos hoy

> **En palabras simples:** Para qué sirven en la industria y la investigación las técnicas usadas aquí, con ejemplos reales.

Nada de lo que usa el brazo de Milo es exclusivo de un proyecto de curso: son las mismas técnicas con que se programan hoy los manipuladores móviles, los brazos colaborativos y las celdas de picking. La diferencia está en la escala y en las herramientas ya hechas que las implementan.

| Método en Milo | Para qué se usa hoy | Ejemplos |
| --- | --- | --- |
| **Cinemática leída del URDF**, sin tabla DH escrita a mano (secciones 5 y 7) | Un solo archivo describe el robot para visualizarlo, simularlo, planificar y controlarlo. Si cambia una pieza, todo se actualiza. | MoveIt 2, KDL y Pinocchio arman la cadena cinemática desde el URDF; es lo estándar en ROS. |
| **Cinemática inversa numérica** por mínimos cuadrados amortiguados, con reinicios aleatorios (sección 10) | Brazos sin solución cerrada: muñecas no esféricas, cobots impresos, humanoides. El amortiguamiento evita movimientos bruscos cerca de singularidades. | KDL trae un solver Levenberg-Marquardt (la misma idea). TRAC-IK combina Newton con reinicios aleatorios. MoveIt Servo usa el jacobiano para teleoperar en tiempo real y frena cerca de singularidades. |
| **Redundancia con pesos**: el lift como séptimo eje que se mueve solo si hace falta (sección 11) | Manipuladores móviles con torso que sube y baja, y brazos industriales montados sobre un riel (séptimo eje lineal). Con más ejes que restricciones, los pesos eligen la postura. | Fetch y TIAGo (torso elevable + brazo), Hello Robot Stretch (lift + brazo telescópico), celdas con riel lineal. En humanoides se generaliza como *whole-body control*. |
| **Espacio de trabajo por muestreo** (Monte Carlo, sección 12) | Diseñar una celda, elegir el robot, o decidir dónde estacionar la base móvil para alcanzar un objeto. | Mapas de alcanzabilidad (por ejemplo, el paquete Reuleaux de ROS) y herramientas de diseño de celdas. |
| **ros2_control + Gazebo**: el mismo controlador en simulación y en el robot (sección 13) | Probar trayectorias y lógica antes de mover el hardware, y correr pruebas automáticas con simulación. | La mayoría de los robots con ROS 2 (brazos UR, Franka, Kinova) traen su descripción y su interfaz de ros2_control. |
| **Cámara de profundidad en la muñeca**, medir antes de agarrar (sección 14) | *Bin picking* y logística, robots de servicio, cocina automatizada. La cámara en la muñeca (*eye-in-hand*) se acerca a donde mira la pinza; la secuencia «medir desde arriba, acercarse y cerrar» es la habitual con cámaras que no ven de muy cerca. | Cámaras de luz estructurada y estéreo activo (Orbbec, Intel RealSense), el mismo principio del Kinect original. |
| **Simulación realista del sensor** y variar la escena (sección 14) | *Sim-to-real*: entrenar o probar detectores y políticas de agarre en simulación para que funcionen en el robot real sin reentrenar. | Modelos de ruido de cámaras en NVIDIA Isaac Sim; el ruido de profundidad proporcional a $`Z^2`$ se usa desde los estudios del Kinect (Nguyen et al., 2012); la aleatorización de dominio (Tobin et al., 2017) se usó, por ejemplo, para la mano robótica de OpenAI. |
| **Calibración mano-ojo** del montaje de la cámara (pendiente) | Saber con precisión dónde está la cámara respecto a la pinza; sin eso, las medidas de la cámara no sirven para agarrar. | `easy_handeye2` y la calibración de MoveIt. |

**Qué cambiaría al llevar Milo a un uso real:** se reemplazaría la IK propia por un planificador que además evite choques (MoveIt 2 con el mismo URDF), y la cámara alimentaría un detector entrenado con escenas variadas. Las piezas de este workspace (URDF, controladores, nombres de topics de la cámara) ya están hechas de forma compatible con eso.

### Investigación paralela: percepción activa con otro brazo

> **En palabras simples:** Mientras se trabajaba en el brazo de Milo, Ivan hizo una investigación aparte sobre cómo un brazo con la cámara en la mano elige desde dónde mirar una fruta tapada (*next-best-view*, NBV), con otro brazo (un Piper con una pinza Pika) y en otro repositorio. **No es parte del plan de Milo y Milo no va a implementar NBV.** Sirvió, eso sí, para mirar la alcanzabilidad del brazo con otra mirada, y Milo le prestó plantillas: la cámara en la pinza, MoveIt 2 con OctoMap y las imágenes etiquetadas automáticamente.

Esa investigación vive en repositorios privados (`Next-Best-View` y `ActivePerceptionArms`), y este es público, así que **no se copian sus resultados ni su bibliografía**. Lo que sigue son solo las ideas de método que también le sirven al brazo de Milo, aunque no se haga NBV:

| Idea | Qué significa para el brazo de Milo |
| --- | --- |
| **Aceptar una pose solo si la pose lograda coincide con la pedida**, verificada con la cinemática directa y no solo con lo que dice el solver (allá, error menor a 5 mm y 3°). | Milo ya es más estricto (0.1 mm y 1e-3 rad por defecto en `kinematics.py`) y la prueba de humo comprueba una pose alcanzable por TF. |
| **Margen a los límites articulares y a la singularidad de la muñeca.** | Por la misma razón geométrica (joint_4 ∥ joint_6, sección 10), `joint_5` ≈ 0 es la candidata a singularidad; falta confirmarlo con el jacobiano (sección 9) antes de usarla como filtro de alcanzabilidad. |
| **No regularizar la IK hacia la postura cero:** allá dejaba ~9 mm y ~8° de error aunque «convergiera». | En Milo no ocurre: el amortiguamiento (0.01) frena el *paso*, no tira hacia `q = 0`, y `arm_ik_node` parte de `/joint_states`. Si algún día se agrega un término de postura, que sea `‖q − q_actual‖²`. |
| **Costo articular ponderado** (las articulaciones grandes pesan más). | `arm_ik_node` ya pesa el lift con 10 para que prefiera mover el brazo. |
| **Medir qué parte de un objeto se ve** con rayos sobre la geometría conocida, porque Gazebo Classic no trae cámara de segmentación. | Es la misma idea con que `generar_dataset_manija.py` proyecta la manija sobre la foto desde la geometría y el TF. |
| **Publicar la verdad de la escena como un topic** (posición de cada objeto). | Hoy la de la puerta está en `/puerta/joint_states`; la de la mesa solo está en el SDF. |
| **Cosas de Gazebo Classic que ya costaron tiempo:** no dibuja la cara trasera de un triángulo, la profundidad ignora la transparencia, y con la interfaz abierta y escenas pesadas las cámaras bajan de 25 Hz. | Aplican si Milo agrega follaje o mallas finas. `prueba_gazebo.sh` ya mide las tasas sin ventanas; falta medirlas con `gzclient` abierto. |
| **La profundidad real llega en milímetros (`16UC1`) y la simulada en metros (`32FC1`).** Allá un nodo republica la simulada en milímetros. | Es la misma brecha que ya documenta `capturar_camara`; si se entrena con datos de los dos mundos, conviene un solo nodo que convierta. |
| **Mando por esfuerzo con gravedad:** con un par de gravedad *constante*, la gravedad suma una rigidez negativa (∂g/∂q) y la pose solo es estable si `kp·I + ∂g/∂q` es definida positiva. | Sirve para el pendiente «mando por esfuerzo con PID por articulación» (sección 23): el PID necesita la gravedad recalculada con la postura actual. Solo aplica a la simulación; el EB300 real usa motores paso a paso en lazo abierto. |

Una precaución: las cifras de esa investigación son de otro brazo y de una escena ilustrativa; no son resultados de Milo.

# Parte III · Base móvil

*Desarrollada por otro equipo. Se resume como contexto: simulación, masas, robot real, seguridad y mapeo.*

<a id="gazebo"></a>

## 16. Simulación en Gazebo

> **En palabras simples:** Resumen de la simulación de la base móvil (la desarrolla otro equipo): el mundo virtual, los sensores simulados y cómo los mismos programas sirven para el robot real.

`./sim.sh` corre `sim_mapping.launch.py`, que junta tres launches: `sim.launch.py` (Gazebo, robot_state_publisher con `lock_arm:=true` y `simple_collision:=true`, y el spawn de Milo 2 cm sobre el suelo), el filtro de seguridad y el mapeo, más RViz. Todos usan el reloj de Gazebo (`use_sim_time`).

### Flujo de datos: los mismos topics en simulación y en el robot

```mermaid
flowchart LR
  KB["teleop<br/>teclado"] -- "/cmd_vel_teleop" --> SF["safety_filter"]
  LID["lidar<br/>Gazebo o RPLIDAR C1"] -- "/scan" --> SF
  LID -- "/scan" --> LF["laser_filters"]
  LF -- "/scan_filtered" --> SLAM["slam_toolbox"]
  SF -- "/cmd_vel (sim)<br/>/diff_drive_controller/cmd_vel_unstamped (real)" --> BASE["diff drive<br/>plugin de Gazebo o<br/>ros2_control + hoverboard"]
  BASE -- "/odom + TF odom→base_footprint" --> SLAM
  SLAM -- "/map + TF map→odom" --> RV["RViz"]
  SF -- "/safety/state<br/>/safety/stop_zone" --> RV
```

En simulación los sensores y la tracción los dan plugins de Gazebo declarados en `andesrobot.sim.xacro`. En el robot real, `sllidar_ros2` publica `/scan` y ros2_control con el driver del hoverboard publica `/odom` y la TF. Por encima de esa capa (seguridad, SLAM, RViz) todo es idéntico.

### Plugins de `andesrobot.sim.xacro`

| Plugin | Publica / recibe | Parámetros |
| --- | --- | --- |
| RPLIDAR C1 (`ray_sensor`) | `/scan`, frame `laser` | 360°, 500 muestras (0.72°), 10 Hz, 0.05–12 m, ruido gaussiano σ = 12 mm |
| IMU | `/imu` | 100 Hz, ruido σ = 2·10⁻⁴ rad/s (giro) y 1.7·10⁻² m/s² (aceleración) |
| Diff drive | recibe `/cmd_vel`; publica `/odom` y TF `odom→base_footprint` | 50 Hz, separación 0.3604 m, diámetro 0.1651 m, 5 N·m y 0.8 m/s² por rueda |
| Joint states | `/joint_states` (30 Hz) | ruedas; las del brazo solo si no está bloqueado ni lo maneja ros2_control |

Fricción de las ruedas μ = 1.2 con contacto rígido (kp = 10⁶, kd = 100); la rueda loca tiene μ = 0 para que deslice. Física ODE a 1 ms por paso, en tiempo real.

### La arena

![Plano de la arena de 24 por 18 metros con cinco zonas: oficina, bodega con tres pasillos, hall central, zona colapsada con escombros y zona de pilares; una línea roja marca el recorrido sugerido desde el spawn en el centro.](../../ros2_ws/src/andesrobot_gazebo/worlds/andesrobot_arena.png)

**Figura 10.** `andesrobot_arena.world`: 24 × 18 m, muros de 1.5 m. Zonas de oficina, bodega, hall, zona colapsada y pilares. En verde, donde cabe Milo girando en el lugar; en rojo, el recorrido sugerido para mapear (unos 203 m). Puertas de al menos 2.2 m y obstáculos de al menos 0.5 m de alto (el lidar escanea a 0.36 m). Milo aparece en (0, 0) mirando a +X.

<a id="masas-base"></a>

## 17. Masas y estabilidad de la base

> **En palabras simples:** Cuánto pesa la base y por qué hubo que agregarle peso (lastre) para que el robot no se volcara en la simulación. Desde la rev. 1 del modelo ya no hace falta: las masas salen de las piezas reales.

**Rev. 1 (8 de noviembre de 2026):** el modelo del equipo de estructura agrega la estructura de perfiles V-slot, las baterías, la electrónica, las carcasas y la cabeza, cada una con su masa real (perfiles a 0.835 kg/m, piezas impresas por vóxeles, electrónica y baterías de sus fichas). El total es **36.8 kg sin lastre** (`ballast_link` ya no existe). Con el brazo plegado y el carro abajo el centro de masa queda a x = 0.082 m, z = 0.445 m: el robot vuelca hacia atrás acelerando a unos 1.8 m/s², hacia adelante frenando a unos 5.9 m/s² y de lado a unos 3.0 m/s² (con el carro arriba, en +0.43 m: 1.3 / 4.3 / 2.2 m/s²), por encima de los 0.8 m/s² del diff drive. Detalle y lista de masas estimadas en `andesrobot_description/docs/ROBOT.md`. Lo que sigue en esta sección es el historial del modelo anterior.

Cada link tiene en su `<inertial>` la masa, el centro de masa y la inercia exportados de Fusion. El xacro **no tiene una lista de componentes** (motores, tornillería, electrónica): cada masa es la pieza sólida completa del CAD, con el material que tenía asignado allí.

| Brazo y lift | kg |
| --- | ---: |
| `arm_base_link_1` | 0.377 |
| `link_1_1` | 0.434 |
| `link_2_1` | 1.338 |
| `link_3_1` | 0.756 |
| `link_4_1` | 0.223 |
| `link_5_1` | 0.225 |
| `link_6_1` | 0.739 |
| dedos (2) | 0.331 |
| **Brazo + pinza** | **4.422** |
| `lift_carriage_link_1` | 0.434 |
| **Carga del lift** | **4.856** |

| Base y columna | kg |
| --- | ---: |
| `base_link` | 5.535 |
| `vertical_column_link_1` | 5.724 |
| ruedas (2) | 2.042 |
| lidar, IMU, rueda loca | 0.231 |
| **Total del CAD (con brazo y carro)** | **18.390** |
| `ballast_link` | 12.000 |
| **Total del modelo** | **30.389** |

**Lastre:** con solo las masas del CAD, el centro de masa quedaba a 0.69 m y el robot se volcaba con unos 1.3 m/s². `ballast_link` representa baterías y electrónica: 12 kg en el piso del chasis (propiedad `ballast_mass`). Con él, el centro de masa baja a 0.45 m y el vuelco ocurre a unos 2.2 m/s² laterales y 2.7 m/s² al frenar, muy por encima de los 0.8 m/s² de aceleración del diff drive.

**Torque de las ruedas:** con 20 N·m por rueda el robot hacía "caballito" (más que el momento del peso sobre el eje, unos 37 N·m) y se volcaba. Se limitó a 5 N·m por rueda, de sobra para 0.8 m/s² (unos 1 N·m).

> **Las masas no están verificadas.** Dependen del material asignado en Fusion: la columna pesa 5.7 kg en el CAD, posiblemente por el material por defecto.

Estas son las masas originales del CAD de todo el robot. Las del brazo ya están corregidas (motores y pinza en ABS, [sección 6](#hardware)): el robot completo pasó de 30.4 a 34.0 kg, y los números de vuelco de arriba se calcularon con la masa anterior.

<a id="fisico"></a>

## 18. Milo físico

> **En palabras simples:** Cómo se conecta el software con las ruedas y el lidar del robot real.

> **Actualización (1-dic-2026):** esta sección describe el stack propio con el que empezó el
> proyecto (driver de ros2_control, `sllidar_ros2`, `robot_mapping.launch.py`). Se quitó del
> repositorio: la base real usa el stack del equipo de navegación (`hoverboard_bridge`,
> `rplidar_ros`, `milo_mapeo`), que es el que funcionó en el robot. Cómo usarlo hoy:
> [`docs/prueba_robot_real.md`](../prueba_robot_real.md). Lo de abajo queda como historia.

`./robot.sh` corre `robot_mapping.launch.py` = `robot.launch.py` + el mismo mapeo que en simulación (con reloj real) + RViz opcional. Antes de arrancar revisa que existan los dos puertos serie.

### ros2_control en tres piezas

1. **Hardware interface** (`hoverboard_hardware_interface`): habla por serie con el hoverboard. Expone velocidad de cada rueda como comando y posición/velocidad como estado. Se carga desde el bloque `<ros2_control>` del URDF (solo con `use_hardware:=true`).
2. **controller_manager** (`ros2_control_node`) a 50 Hz.
3. **Controladores** (`milo_controllers.yaml`): `joint_state_broadcaster` y, cuando este termina de arrancar, `diff_drive_controller`.

```math
\omega_{L} = \frac{v - \omega\,b/2}{r}, \qquad \omega_{R} = \frac{v + \omega\,b/2}{r}, \qquad b = 0.3604\ \text{m},\ r = 0.08255\ \text{m}
```

Lo que hace el `diff_drive_controller` con el comando $`(v, \omega)`$ del robot. Al revés, integra la velocidad de las ruedas para la odometría (`/odom` y TF `odom→base_footprint`, igual que el plugin de Gazebo). Límites: 0.4 m/s y 1.0 rad/s; 0.8 m/s² y 1.5 rad/s². Si no recibe comandos en 0.5 s, se detiene.

**Se lee así:** para que el robot avance a $`v`$ m/s y gire a $`\omega`$ rad/s, cuánto debe girar cada rueda. Al girar, la rueda de afuera va más rápido que la de adentro.

- $`b`$: distancia entre ruedas; $`r`$: radio de la rueda.

**Ejemplo:** avanzar recto a 0.2 m/s: ambas ruedas a 0.2 / 0.08255 = 2.4 rad/s. Girar en el lugar a 1 rad/s: una rueda a −2.2 y la otra a +2.2 rad/s.

### Driver del hoverboard

Firmware `hoverboard-firmware-hack-FOC` (`VARIANT_USART`) a 115200 baudios. El driver se basa en `DataBot-Labs/hoverboard_ros2_control` (Apache-2.0). Cada mensaje empieza con `0xABCD` y termina con un XOR de los campos como checksum. Se envían `steer` y `speed` (diferencia y promedio de las ruedas); el hoverboard devuelve rpm, contadores Hall, voltaje de batería y temperatura.

| Calibración (probada en Milo) | Valor | Por qué |
| --- | --- | --- |
| Sentido | `izq = −der_cmd, der = −izq_cmd` | el avance salía invertido y el giro bien: esto invierte solo la traslación |
| Encoders | cruzados y con signo negado | consistente con lo anterior |
| Velocidad máxima por rueda | 6 km/h (1.67 m/s) | tope duro en el driver |
| Rampa | 0.5 m/s² | sin arranques ni frenadas bruscas (de 6 km/h a 0 en unos 3.3 s) |
| Encoder | 90 pasos/vuelta | 15 pares de polos × 6 estados Hall (4° por paso) |

### Lidar y puertos

`sllidar_node` a 460800 baudios, modo `Standard`, frame `laser` (el mismo de la simulación). El lidar y el hoverboard aparecen como `/dev/ttyUSBx` con un número que cambia según el orden de conexión. Las reglas de `docker/udev/99-milo.rules` los fijan como `/dev/rplidar` y `/dev/hoverboard`; todavía tienen valores `CAMBIAR_…` por completar con `./robot.sh puertos`. Mientras tanto se pasan a mano con `LIDAR=/dev/ttyUSB0 HOVER=/dev/ttyUSB1 ./robot.sh`.

El filtro de seguridad envía su salida a `/diff_drive_controller/cmd_vel_unstamped`. La primera prueba se hace con las ruedas en el aire: con `i` ambas ruedas avanzan y con `j` gira a la izquierda.

<a id="seguridad"></a>

## 19. Filtro de seguridad

> **En palabras simples:** Un programa que frena el robot antes de chocar: mira el [lidar](#g-lidar) y, si hay algo delante, baja la velocidad y luego para.

`safety_filter` se interpone entre el teclado y las ruedas: recibe `/cmd_vel_teleop` y `/scan`, y a 20 Hz publica la velocidad segura. Es igual en simulación y en el robot. La parte ROS está en `safety_filter.py`; la matemática, en `logic.py`, que se prueba sin ROS.

Cada scan se pasa a puntos $`(x, y)`$ en `base_footprint` con la TF del lidar (se lee una vez). Se descartan los puntos dentro de la caja del robot + 2 cm, que son lecturas del propio Milo (la columna).

### Corredor y escala de velocidad

Solo cuentan los puntos dentro del corredor (ancho del robot + `side_margin` a cada lado) y en la dirección de avance. Si va hacia adelante, solo importa lo de adelante; si retrocede, lo de atrás. Así siempre puede alejarse de un obstáculo.

```math
s(d) = \begin{cases} 0 & d \le d_{\text{stop}} \\ \dfrac{d - d_{\text{stop}}}{d_{\text{slow}} - d_{\text{stop}}} & d_{\text{stop}} < d < d_{\text{slow}} \\ 1 & d \ge d_{\text{slow}} \end{cases} \qquad v_{\text{out}} = s(d)\cdot \mathrm{clip}(v, \pm v_{\max})
```

$`d`$ es la distancia libre desde el borde del robot (frente en x = 0.44 m, cola en x = −0.12 m) hasta el punto más cercano del corredor. Con $`d_{\text{stop}} = 0.30`$ m y $`d_{\text{slow}} = 0.70`$ m, a 0.5 m va a la mitad de la velocidad pedida.

**Se lee así:** el filtro de seguridad multiplica la velocidad pedida por un factor $`s`$ entre 0 y 1 que depende de la distancia $`d`$ al obstáculo más cercano: lejos (más de 0.70 m) no cambia nada, cerca (menos de 0.30 m) frena del todo, y en medio frena en proporción.

**Ejemplo:** obstáculo a 0.5 m: $`s`$ = (0.5 − 0.3)/(0.7 − 0.3) = 0.5, el robot va a la mitad de la velocidad pedida.

```math
r_{\text{giro}} = \max\big(\lVert(x_{\max}, w/2)\rVert,\ \lVert(x_{\min}, w/2)\rVert\big) = \lVert(0.44,\ 0.25)\rVert = 0.506\ \text{m}
```

Radio que barre la esquina más lejana al girar en el lugar. Si hay un punto a menos de $`r_{\text{giro}} + 0.15 = 0.656`$ m del centro, se bloquea el giro ($`\omega = 0`$).

**Se lee así:** al girar en el lugar, la esquina más lejana del robot dibuja un círculo; su radio es la distancia del centro a esa esquina (Pitágoras con el largo y el medio ancho).

**Ejemplo:** $`\sqrt{0.44^2 + 0.25^2}`$ = 0.506 m. Con 15 cm de margen, si hay algo a menos de 0.656 m del centro no se permite girar.

| Parámetro (`safety.yaml`) | Valor | Efecto |
| --- | ---: | --- |
| `stop_distance / slow_distance` | 0.30 / 0.70 m | se detiene / empieza a frenar |
| `side_margin` | 0.10 m | holgura a cada lado del corredor |
| `rotation_clearance` | 0.15 m | holgura para girar en el lugar |
| `max_linear / max_angular` | 0.4 m/s / 1.0 rad/s | recorte del comando |
| `footprint_x_min / x_max / half_width` | −0.12 / 0.44 / 0.25 m | caja del robot, medida en las mallas |
| `scan_timeout` | 0.5 s | sin lidar, se detiene |
| `cmd_timeout` | 0 (apagado) | mantiene el último comando (el teleop por teclado no repite) |

Publica siempre, aunque sea velocidad 0: si el nodo se cae, el `diff_drive_controller` deja de recibir y se detiene a los 0.5 s. También publica `/safety/state` (texto, solo cuando cambia) y `/safety/stop_zone` (rectángulo para RViz).

<a id="slam"></a>

## 20. Mapeo (SLAM)

> **En palabras simples:** Cómo el robot arma un mapa del lugar mientras se mueve ([SLAM](#g-slam)).

`mapping.launch.py` se usa igual en simulación y en el robot (solo cambia `use_sim_time`).

1. **laser_filters** (`rplidar_c1_filter.yaml`): la columna queda unos 0.4 m detrás del lidar y tapa ±4.5° alrededor de 180°. Se anulan los sectores con |ángulo| > 173° y las lecturas fuera de 0.15–12 m. Resultado: `/scan_filtered`.
2. **slam_toolbox** en modo *online async*: con `/scan_filtered` y la odometría arma `/map` y publica la TF `map→odom`. Si llega un scan mientras procesa otro, lo salta.

| Parámetro de slam_toolbox | Valor |
| --- | ---: |
| Resolución del mapa | 0.05 m |
| Rango láser usado | 0.15 – 12 m |
| Procesar un scan nuevo tras moverse / girar | 0.25 m / 0.25 rad |
| Actualización del mapa | cada 2 s |
| Cierre de lazos | activo, búsqueda hasta 3 m |
| Solver | Ceres, Levenberg-Marquardt |

El mapa se guarda con `./sim.sh mapa nombre` (o `./robot.sh mapa`), que llama a `map_saver_cli` y deja `nombre.pgm` + `nombre.yaml` en `andesrobot_slam/maps/`.

# Parte IV · Estado

*Qué se probó, qué falló en el camino, qué falta y cómo usarlo.*

<a id="validacion"></a>

## 21. Validación

> **En palabras simples:** Qué se probó y con qué resultado. Hay pruebas automáticas (programas que revisan las cuentas) y pruebas en el simulador.

### Pruebas automáticas (pytest, sin ROS corriendo)

Corridas dentro del contenedor (la última vez el 17 de octubre de 2026, en la revisión completa): **11 de 11** en `test_kinematics.py` (desde entonces se agregaron 5 pruebas en `test_torques.py`, 4 en `test_medidas.py` y 7 en `test_revisar_docs.py`, que no necesitan ROS y se corrieron el 29 de octubre fuera del contenedor y pasan) y **11 de 11** en `andesrobot_safety` (estas últimas se volvieron a correr el 24 de octubre de 2026 fuera del contenedor, con `pytest` y numpy). Las cinco últimas del brazo se agregaron en esa revisión.

| Prueba | Qué comprueba | Resultado |
| --- | --- | --- |
| `pose_cero_coincide_con_el_urdf` | TCP en cero = (−0.232577, 0, 0.819077) m desde la base del brazo, orientación identidad | ✅ pasa |
| `jacobiano_igual_a_diferencias_finitas` | parte lineal de $`J`$ vs. diferencias finitas, tolerancia $`10^{-8}`$ | ✅ pasa |
| `ik_llega_a_poses_alcanzables` | 20 poses aleatorias, 6 ejes, error ≤ 1 mm | ✅ pasa |
| `ik_con_lift` | 10 poses aleatorias con 7 ejes + un punto a 5 cm del suelo frente a Milo | ✅ pasa |
| `cuaternion_ida_y_vuelta` | 50 rotaciones, matriz → cuaternión → matriz | ✅ pasa |
| `duracion_de_trayectoria` | fórmula de duración, velocidad común y por articulación | ✅ pasa |
| `jacobiano_angular_igual_a_diferencias_finitas` | parte angular de $`J`$ (7 ejes) vs. derivar la orientación de la FK, tolerancia $`10^{-6}`$; el lift no gira nada | ✅ pasa |
| `limites_dan_la_vuelta_o_recortan` | 189° pasa a −171° (misma posición física) y el lift se recorta a 0.6 m | ✅ pasa |
| `log_de_rotacion_ida_y_vuelta` | vector de rotación ↔ matriz en 6 ángulos, incluido 180°, donde la fórmula general se indefine | ✅ pasa |
| `ik_rechaza_pose_fuera_de_alcance` | un punto a 3 m devuelve éxito = falso con el error en metros (el nodo no mueve el brazo) | ✅ pasa |
| `pose_de_ros_a_matriz` | el `PoseStamped` de ROS pasa a la matriz 4×4 de la IK sin cambiar posición ni orientación | ✅ pasa |
| `libre_avanza_y_satura` | sin obstáculos avanza, recortado a la velocidad máxima | ✅ pasa |
| `para_en_stop_distance / frena_en_zona_lenta` | se detiene a 0.30 m y frena proporcionalmente antes | ✅ pasa |
| `puede_retroceder_con_muro_adelante / para_atras` | con muro adelante puede retroceder; atrás también se detiene | ✅ pasa |
| `pasa_puerta_de_1m` | los marcos de una puerta de 1 m quedan fuera del corredor | ✅ pasa |
| `giro_bloqueado… / giro_permitido…` | bloquea el giro si hay algo dentro del radio de giro, lo permite si hay espacio | ✅ pasa |
| `ignora_columna_propia` | los puntos de la columna no cuentan como obstáculo | ✅ pasa |
| `nav_curva_en_puerta_permitida` | en modo navegación (`turn_check_only_in_place`), una curva suave entre dos paredes a 0.45 m a cada lado (una puerta) no se bloquea | ✅ pasa |
| `nav_giro_en_el_lugar_en_puerta_bloqueado` | en ese mismo modo, girar en el lugar dentro de la puerta sigue bloqueado (la esquina pegaría en el marco) | ✅ pasa |

### Pruebas en Gazebo

| Prueba | Resultado medido | Estado |
| --- | --- | --- |
| Arranque de los controladores del brazo (sin Docker y en Docker) | los 3 controladores en `active` | ✅ bien |
| Pose alcanzable (0.5048, −0.2163, 1.862) en `base_footprint` | TF medido (0.505, −0.216, 1.862), orientación igual; lift en +0.19 | ✅ bien |
| Marcador: soltar en (0.70, 0, 0.60), pinza hacia abajo | TF medido (0.700, 0.000, 0.600); lift bajó a −0.40 | ✅ bien |
| Estabilidad de la base mientras el brazo se mueve | sin vuelco (inclinación ≤ 0.002 rad); se desplazó 1.5 cm | ✅ bien |
| Pinza a 0.016 m | meta alcanzada | ✅ bien |
| Tres poses con las masas reales (brazo de 8.05 kg), incluida una con el brazo estirado hacia el lado | error del TCP ≤ 0.1 mm en las tres | ✅ bien |
| Cámara de la pinza: 4 canales, con la mesa de prueba | 14.9 Hz cada uno, frames correctos, objetos visibles en color, profundidad e IR (sección 14) | ✅ bien |
| Paneles de la cámara en RViz (10 de octubre) | color, infrarrojo y profundidad se ven en los paneles de `arm.rviz` | ✅ bien |
| Profundidad a menos de 0.25 m | los dedos y todo lo que queda a menos de 0.25 m del lente sale sin dato (negro en la imagen, sin puntos en la nube) | ⚠️ limitación del sensor (sección 14) |
| Simulación de mapeo (`lock_arm:=true`) | Milo aparece, `/scan` a 10 Hz, `/odom` a 50 Hz, base nivelada | ✅ bien |
| Objetivo bajo justo delante de la base (en `preparacion_ws`) | la trayectoria atraviesa la base: Gazebo bloqueó el brazo a 5.9 cm del objetivo y el controlador igual reportó éxito | ❌ falla conocida |
| Tolerancias de meta (9 de octubre): pinza mandada dentro del tablero de la mesa | la mesa frena la pinza a 6 mm del objetivo y el controlador **aborta** (GOAL_TOLERANCE_VIOLATED) en vez de reportar éxito; las tres poses normales siguen terminando bien | ✅ bien |
| Revisión del 17 de octubre, sin ventanas (`gui:=false rviz:=false`) | los 3 controladores activos a los 4 s del arranque; pose alcanzable (0.5048, −0.2163, 1.862) → TF (0.505, −0.216, 1.862); los 4 canales de la cámara a 14.8–15.0 Hz; la pinza abre a 0.016 y cierra a −0.007 (el dedo izquierdo copia en espejo); los tres objetos quedan sobre la mesa anclada al mundo; al apagar no quedan procesos huérfanos | ✅ bien |
| 17 de octubre, sin MoveIt (`moveit:=false`): pinza mandada 2 cm **dentro** del tablero, desde arriba y desde el costado | en los dos casos el controlador reporta **éxito** y el TCP llega al milímetro: el contacto no frena el brazo, sino que **inclina la base 3° y la corre 3.5 cm hacia atrás**. Con las articulaciones mandadas en posición (infinitamente rígidas), el choque se transmite al robot entero. El abort del 9 de octubre fue un caso afortunado: las tolerancias de meta no son una detección confiable de choques en Gazebo | ⚠️ limitación (sección 23) |
| 18 de octubre, **MoveIt 2** (`moveit:=true`), sin ventanas | `move_group` activo 2 s después de los controladores; la mesa aparece en la escena (`mesa_tablero`, `mesa_pata`); la pose de validación se planifica (32 puntos, 3.1 s) y el TCP llega a menos de 2 mm; **la pose 2 cm dentro del tablero se rechaza** (OMPL: ninguna solución de IK libre de choques, código FAILURE) y el brazo no se mueve; al mirar la mesa, el OctoMap de la cámara se llena (690 KB a 2 cm); la pinza abre y cierra; sin procesos huérfanos. Todo en `scripts/prueba_gazebo.sh` | ✅ bien |
| 7 de noviembre, **pinza por fuerza** (`scripts/prueba_pinza.py`, sin ventanas): cajas fijas de 10, 20, 30, 40 y 45 mm entre los dedos | los dedos se frenan a 0.05 mm del ancho y tiemblan menos de 0.05 mm, 20 de 20 cierres; en vacío cierran del todo. Antes, con el contacto rígido de Gazebo, 3 de cada 10 cierres saltaban de 3 a 6 mm, y con el dedo izquierdo como *mimic* la pinza no abría del todo (−11 mm en vez de −16). La prueba de humo pasa completa | ✅ bien |
| 7 de noviembre, **levantar una caja suelta** (`scripts/prueba_levantar.py`, sin ventanas): caja de 30 mm de 0.1, 0.3, 0.5 y 1 kg apoyada en un pedestal, cerrar, subir el lift 5 cm, sostener 10 s | con el brazo por posición la caja **no subió** (0 mm de 50: los dedos se deslizaron por encima). Con el brazo por velocidad, apriete de 2 mm por dedo y contacto de $`10^6`$ N/m: de 0.1 a 0.5 kg sube con la pinza y se corre 0.05–0.4 mm en 10 s (8 de 8); con 1 kg resbala 2–3 mm. Cerrando del todo, la caja se iba de lado (3.8 mm con 1 kg). `prueba_pinza.py` con estos cambios: apertura a menos de 0.1 mm del ancho, temblor < 0.25 mm. Prueba de humo completa en verde con MoveIt y con `arm_ik_node` | ✅ bien hasta 0.5 kg |
| 7 de noviembre, **agarrar con la cámara** (`ros2 run andesrobot_arm agarre_node tenedor`, sin ventanas, `objetos:=tenedor octomap:=false`) | 3 de 3 (una partiendo con la pinza baja junto a la mesa): la visión ubica el tenedor a 1 cm de su centro (168 × 21 × 14 mm medidos), la pinza baja hasta 25 mm sobre la mesa, los dedos se frenan a 27.1 mm, sube 10 cm y se retrae; Gazebo muestra el tenedor en la mano, inclinado ≤ 8°. Con `agarre_node taza`, la detecta (81 mm) y avisa que no cabe. **12 de 12** en `test_agarre.py` (24 casos con los parámetros) | ✅ bien con el tenedor |
| 9 de noviembre, **modelo de objetos nuevo del equipo** (`scripts/prueba_objetos.sh`, sin ventanas, una simulación limpia por prueba) | acercar la pinza a la taza: 2 de 2 (0.101 y 0.106 m); agarrar el tenedor: 2 de 4 (una vez no pudo retraer el brazo, otra no lo encontró); cuchara 0 de 2 (la bajada aborta, código −4); martillo 0 de 2 (MoveIt halla solo el 90 % de la bajada). En `evaluar_objetos.py`: 9 de 26 objetos (el modelo anterior, 3 de 26) | ⚠️ el modelo sirve; fallan agarres (P15) |

El robot físico (hoverboard, lidar y mapeo real) no se probó como parte de este informe; la calibración del driver viene documentada como "ya probada en el robot".

<a id="problemas"></a>

## 22. Problemas y soluciones

> **En palabras simples:** Problemas que aparecieron durante el trabajo, por qué pasaban y cómo se resolvieron. Útil para no repetirlos.

| Problema | Causa | Solución |
| --- | --- | --- |
| Milo se volcaba en simulación | centro de masa a 0.69 m con las masas del CAD; 20 N·m por rueda levantaban la rueda loca | lastre de 12 kg y 5 N·m por rueda (sección 17) |
| La columna aparecía como obstáculo en el scan | queda ~0.4 m detrás del lidar y tapa ±4.5° | `laser_filters` quita \|ángulo\| > 173°; el filtro de seguridad descarta puntos dentro del robot |
| En el robot real el avance salía invertido | cableado y sentido de los motores | el driver cruza y niega los comandos y encoders (sección 18) |
| El controller_manager del brazo no arrancaba | `gazebo_ros2_control` (Humble) no lee el URDF con comentarios XML | `arm_sim.launch.py` quita los comentarios |
| `/joint_states` duplicado | plugin de Gazebo y `joint_state_broadcaster` publicaban lo mismo | con `arm_control:=true` el plugin publica solo las ruedas |
| Compilar sin Docker rompe el contenedor | el contenedor reutiliza `ros2_ws/install/` | sin Docker, compilar con `--build-base`/`--install-base` fuera de `ros2_ws` |
| `No module named 'rclpy._rclpy_pybind11'` | VS Code activa Anaconda (Python 3.13); Humble usa 3.10 | `conda deactivate`. En Docker no pasa |
| `gzserver` muere al arrancar (código 255) | un Gazebo anterior quedó ocupando el puerto 11345 | `killall gzserver gzclient` o `./sim.sh stop` |
| RViz no mostraba el modelo si se abría después | el modelo se publica una vez y RViz escuchaba en `Volatile` | `arm.rviz` usa `Transient Local` |
| Soluciones de IK pegadas en ±π | recortar en ±π impide dar la vuelta | envolver en vez de recortar si el rango cubre 2π |
| Los objetos de la mesa de prueba caían al suelo | Gazebo no hace chocar los links de un mismo modelo | `<self_collide>true` en `mesa_prueba.sdf` |
| `arm_sim` se caía (segfault) al arrancar | nodos de pruebas anteriores seguían vivos y publicaban otro `robot_description` | cerrar todos los procesos de ROS antes de relanzar (`./sim.sh stop`) |
| El controlador reportaba éxito con el brazo bloqueado | `arm_controller` no tenía tolerancias de meta | tolerancias en `arm_controllers.yaml` (0.02 rad, lift 5 mm, 1 s de margen). Sirven solo si la física frena el brazo; en Gazebo con mando por posición casi nunca pasa (sección 21): la solución de fondo es revisar choques antes de mover (MoveIt 2) |
| Ventanas de Gazebo o RViz negras | OpenGL sin aceleración utilizable en el contenedor | `./sim.sh software` (render por CPU) |

<a id="pendientes"></a>

## 23. Pendientes

La lista corta y ordenada, con lo mínimo para empezar cada tarea, está en [`docs/PENDIENTES.md`](../PENDIENTES.md); esta sección tiene el contexto largo.

> **En palabras simples:** Lo que falta. Lo más importante: medir el brazo real (topes, piezas) y escribir el programa que mueva los motores reales.

### Repositorio

- Integración continua: desde el 29 de octubre GitHub Actions corre en cada cambio las pruebas que no necesitan ROS (`andesrobot_safety`, `test_torques.py`, `test_medidas.py`, `test_revisar_docs.py`), `flake8` a 99 columnas en el brazo y la revisión de documentos (`scripts/revisar_docs.py`). Falta correr también `test_kinematics.py`, que necesita ROS, con un contenedor `ros:humble`; la prueba de humo de Gazebo se sigue corriendo a mano.

### Brazo

- **Límites provisorios** (±π, 20 N·m, 1 rad/s): medir los topes físicos y los motores. La IK puede devolver posturas que el brazo real no hace.
- **Masas**: desde la rev. 1 del modelo (8 de noviembre) las piezas impresas tienen la masa de su impresión (PLA, por vóxeles) y los motores son los instalados (sección 6). Faltan los reductores EBA y pesar las piezas reales.
- **La cabeza y el brazo**: la cabeza (rev. 1) ocupa el final de la carrera del carro. MoveIt no revisa el choque de `link_3_1` con la cabeza, porque chocan en la pose cero (par `Default` del SRDF, que hace falta porque Gazebo arranca el brazo en cero). Arreglarlo arrancando el brazo en la pose plegada (`initial_value` en `andesrobot.arm_control.xacro`) y regenerando los pares.
- **Muñeca del CAD vs. EB300**: d₄, d₅ y d₆ difieren 10–32 mm del DH oficial (sección 5). Decidir cuál es la buena midiendo el brazo.
- **Cámara**: hacer realista la profundidad (nodo `gemini_realista`, sección 14), conectar la cámara real con `OrbbecSDK_ROS2`.
- **Confirmar los desplazamientos a lo largo de los ejes** (orígenes en los acoplamientos, sección 5) midiendo el brazo real.
- **Sin driver del brazo real**: el control existe solo en Gazebo. El EB300 se controla con un Arduino MEGA 2560 y 6 drivers TB6600; el camino natural es un plugin de ros2_control que hable por serie con el Arduino, como el del hoverboard.
- **Choques**: con MoveIt 2 (el default) se evitan antes de mover (sección 13); con `moveit:=false` la IK propia puede atravesar la base, la columna o la mesa, y Gazebo **no la frenaba** con el mando por posición (sección 21; con el de velocidad, del 7 de noviembre, no se volvió a medir). Pendiente en MoveIt: probar pick_ik con `ik:=pick_ik` (reemplazo de KDL que falla menos cerca de los límites; TRAC-IK no tiene paquete para Humble) y el suavizado con `suavizado:=ruckig` (ambos ya están como opciones, sin probar en la simulación), los objetos de la mesa como objetos conocidos (hoy el OctoMap los vuelve obstáculos y no se pueden agarrar), afinar el OctoMap (resolución, filtrado del propio robot) y, si la base se moviera, pasar la escena a un frame fijo al mundo.
- **Giros largos cerca de ±π**: con los límites provisorios una articulación no puede pasar de ±π, así que un objetivo «al otro lado» obliga a casi una vuelta completa (medido: `joint_1` recorre 6.08 rad en 12.2 s en vez de 0.2 rad). Se arregla con los topes reales.
- **Desafío de la puerta** (sección 14): probar el detector con fotos de una puerta real y sumarlas al entrenamiento; fijar la posición de la manija con la profundidad y guiar los últimos centímetros con la imagen a color; el movimiento de bajar la manija y empujar; después, tirar y el pestillo.
- **La base resbala en Gazebo** (~1 mm por movimiento del brazo, sección 14): la causa es el solver de ODE con 50 iteraciones; el arreglo (`<iters>200</iters>` en el `<physics>` de los dos mundos) se aplicó el 5 de noviembre; falta medir el factor de tiempo real de la simulación completa y comprobar que la base maneja igual. Ojo: el 7 de noviembre, ya con el brazo por velocidad, la base quedó 1 cm adelante y girada 0.8° tras unos 30 movimientos; volver a medir.
- **Mando por velocidad, no por esfuerzo**: hasta el 7 de noviembre Gazebo colocaba las articulaciones en el ángulo pedido, de un salto en cada paso: un objeto agarrado no subía con la pinza, y un choque movía al robot entero en vez de frenar el brazo (medido el 17 de octubre: 3° de inclinación de la base). Ahora el brazo va por velocidad y levanta objetos (sección 13), pero Gazebo impone esa velocidad sin límite de fuerza, así que un choque probablemente siga sin frenarlo (no medido). La alternativa para eso es mando por esfuerzo con PID por articulación (P10).

### Robot físico (según `ROBOT.md`)

- Completar las reglas udev con los datos reales de los adaptadores.
- Verificar el yaw de `laser_joint` según cómo quede montado el conector del C1, y el plano de escaneo (+30 mm estimado).
- Calibrar `wheel_radius` y `wheel_separation` en `milo_controllers.yaml`.
- Pesar las piezas que la rev. 1 del modelo marca como estimadas (ruedas, rueda loca, carro del elevador, monitor) y agregar las que faltan (motor del elevador, cables, reductores EBA); lista en `ROBOT.md`.

<a id="uso"></a>

## 24. Cómo usarlo

> **En palabras simples:** Los comandos para ejecutar todo. Para quien vaya a usar el proyecto en su computador.

Desde `~/milo_ws`. El código se edita en el PC; Docker ejecuta. Al terminar: Ctrl+C en la terminal 1 y `./sim.sh stop`.

### Mapeo en simulación

```bash
./sim.sh                  # terminal 1: Gazebo + Milo + seguridad + SLAM + RViz
./sim.sh teleop           # terminal 2: i adelante, , atrás, j/l girar, k frenar
./sim.sh mapa arena_1     # terminal 3: guardar el mapa
```

### Brazo en simulación

```bash
./sim.sh brazo            # en RViz: herramienta Interact (tecla i), arrastrar la esfera naranja

./sim.sh shell            # otra terminal: mandar una pose o mover la pinza
ros2 topic pub --once /arm/target_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: base_footprint}, pose: {position: {x: 0.5048, y: -0.2163, z: 1.862},
    orientation: {x: -0.1252, y: 0.5501, z: -0.7869, w: 0.2502}}}"
ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [right_finger_joint, left_finger_joint], points: [{positions: [0.016, -0.016], time_from_start: {sec: 1}}]}}"
```

Agarrar un objeto de la mesa con la cámara (sección 13, «Agarrar un objeto con la cámara»):

```bash
./sim.sh shell            # terminal 1: la mesa con el tenedor, sin OctoMap
ros2 launch andesrobot_arm arm_sim.launch.py objetos:=tenedor octomap:=false

./sim.sh shell            # terminal 2: ver, agarrar, levantar y retraer
ros2 run andesrobot_arm agarre_node tenedor
```

### Puerta y detector de la manija

```bash
./sim.sh shell            # terminal 1: la puerta en vez de la mesa
ros2 launch andesrobot_arm arm_sim.launch.py puerta:=true octomap:=false

./sim.sh shell            # terminal 2: generar fotos etiquetadas (~10 s cada una)
cd /ros2_ws/src/andesrobot_arm/scripts
python3 generar_dataset_manija.py --n 300 --variar 5 --semilla 1 --salida /ros2_ws/datasets/manija_sim/train
python3 generar_dataset_manija.py --n 60 --variar 5 --semilla 2 --salida /ros2_ws/datasets/manija_sim/val
python3 entrenar_manija.py --tarea pose       # con la simulación apagada; ~6 min
```

### Milo físico

```bash
./robot.sh puertos                               # ver qué /dev/ttyUSBx es cada uno (10c4 = lidar)
LIDAR=/dev/ttyUSB0 HOVER=/dev/ttyUSB1 ./robot.sh  # la primera vez, con las ruedas en el aire
./robot.sh teleop
./robot.sh rviz                                  # en otro PC de la misma red
```

### Pruebas y figuras (dentro de `./sim.sh shell`)

```bash
source /ros2_ws/install/setup.bash
cd /ros2_ws/src/andesrobot_arm && python3 -m pytest -q test
cd /ros2_ws/src/andesrobot_safety && python3 -m pytest -q test
cd /ros2_ws/src/andesrobot_arm && python3 scripts/figuras.py docs/figuras   # tras cambiar la geometría
```

---

*La figura A se dibuja con `andesrobot_arm/scripts/fig_articulaciones.py` a partir del URDF y las mallas STL. Las figuras B y C son esquemas dibujados con `andesrobot_arm/scripts/fig_lazo_cerrado.py` y `fig_lazo_moveit.py`. Figuras 1–5 generadas con `andesrobot_arm/scripts/figuras.py` a partir del URDF procesado y las mallas STL; la figura 6 y las distancias de la sección 5 se calcularon con `ArmKinematics` sobre el mismo URDF; la figura 7 son capturas de la cámara simulada (`capturar_camara`); la figura 8 es `andesrobot_gazebo/worlds/andesrobot_arena.png`; las figuras 9 y 10 son fotos de la cámara simulada con las etiquetas de `generar_dataset_manija.py` y las predicciones del modelo entrenado con `entrenar_manija.py`. Masas leídas del URDF procesado. Medidas en metros y radianes salvo que se indique otra unidad.*
