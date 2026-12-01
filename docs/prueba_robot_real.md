# Probar a Milo real, paso a paso

**En palabras simples:** esta es la lista ordenada para pasar de «Milo apagado y los cables
sueltos» a «Milo hace el reto con todos los grupos». Va de lo más simple a lo más completo: primero
se comprueba que el computador ve cada aparato, después se prueba cada cosa **sola** (control,
ruedas, lidar, cámara, brazo) y recién al final todo junto. Si un paso falla, no sigas al
siguiente: cada paso dice qué tiene que pasar y qué revisar si no pasa.

Todo corre en **un computador** (el portátil que va con Milo) dentro de **un contenedor de Docker**
(se llama `milo`); los comandos se escriben en una terminal, en la carpeta `~/milo_ws`. La parte de
voz (HRI) corre en su propio contenedor (`hri`) y se suma al final.

> **Qué está probado y qué no (29-nov-2026).** Con el robot: el brazo con sliders y MoveIt
> (25/26-nov, con el driver en la Jetson), la cámara y la detección, y el mapeo del equipo en la
> Jetson. **Solo con hardware falso** (sin el robot): `./robot.sh todo`, `./robot.sh sensores`,
> grabar y reproducir, los pedidos del orquestador, la parada del brazo por
> `/base/emergency_stop` y el control de Xbox dentro del contenedor. Esos pasos llevan la marca
> **(sin probar en el robot)**: la primera vez, hacerlos despacio y con alguien en el corte de
> energía.

## Contenido

0. [La forma rápida: la prueba automática](#0-la-forma-rápida-la-prueba-automática)
1. [Seguridad, antes de todo](#1-seguridad-antes-de-todo)
2. [Preparar el computador (una vez)](#2-preparar-el-computador-una-vez)
3. [Enchufar y ver qué hay: `./robot.sh sensores`](#3-enchufar-y-ver-qué-hay-robotsh-sensores)
4. [Control de Xbox](#4-control-de-xbox)
5. [Ruedas y lidar](#5-ruedas-y-lidar)
6. [Cámara de la pinza](#6-cámara-de-la-pinza)
7. [Brazo: calibrar la pose de arranque](#7-brazo-calibrar-la-pose-de-arranque)
8. [Brazo: mover y grabar las rutinas](#8-brazo-mover-y-grabar-las-rutinas)
9. [Todo junto en un comando](#9-todo-junto-en-un-comando)
10. [Con los otros grupos (HRI y Visión)](#10-con-los-otros-grupos-hri-y-visión)
11. [Micrófono y parlantes](#11-micrófono-y-parlantes)
12. [Apagar](#12-apagar)
13. [Si algo falla](#13-si-algo-falla)
14. [Hoja para anotar](#14-hoja-para-anotar)
15. [Glosario](#15-glosario)
16. [Probar cada parte por separado (por grupo)](#16-probar-cada-parte-por-separado-por-grupo)

## 0. La forma rápida: la prueba automática

Casi todo lo que sigue se puede comprobar con **un comando**, que hace cada prueba que no necesita
a una persona, pregunta en la terminal las que sí la necesitan y deja un informe escrito:

```bash
./robot.sh probar
```

Sin nada más, revisa lo que se puede revisar **sin mover nada**: los aparatos enchufados (paso 3),
que el Arduino del brazo conteste, que ruedas y lidar den datos (paso 5; el motor del lidar gira,
las ruedas no) y la cámara con la detección (paso 6). Otras formas:

| Comando | Qué prueba | ¿Se mueve algo? | Tarda |
|---|---|---|---|
| `./robot.sh probar` | sensores, Arduino, ruedas y lidar, cámara | no (solo el motor del lidar) | ~1 min |
| `./robot.sh probar sin-robot` | lo que no necesita hardware: pruebas del código, documentos, el brazo con un Arduino falso (y que la parada de la base lo detenga) y el reto entero con el orquestador de HRI | no | ~4 min |
| `./robot.sh probar xbox` | que lleguen los botones del control (pide apretar A) | no | 10 s |
| `./robot.sh probar brazo` | **mueve el brazo**: cada articulación 3° y de vuelta, y la garra; pregunta después de cada una si se movió | **sí**, solo si escribes `s` | ~2 min |
| `./robot.sh probar completa` | todas, en orden | sí (la etapa brazo) | ~8 min |
| `./robot.sh probar camara xbox` | las etapas que se nombren | según cuáles | |

Cada línea del resultado dice `OK`, `FALLA` (con la causa más probable) o `SALTADA` (faltaba
algo o una persona). El informe queda en `ros2_ws/resultados/pruebas/<fecha>.txt` (sirve para
llenar la [hoja del paso 14](#14-hoja-para-anotar)). Con `SIN_PREGUNTAS=1 ./robot.sh probar ...`
no pregunta nada y salta lo que necesita a alguien. Antes de correrlo, cerrar lo que esté
abierto (`./robot.sh brazo-pc`, `todo`, `xbox`...): usan los mismos puertos.

Para probar **una sola parte** (el brazo con el control, la voz de HRI, el registro de caras de
Visión, el mapeo), ver la [sección 16](#16-probar-cada-parte-por-separado-por-grupo).

Lo que **no** hace sola y sigue siendo a mano: calibrar el brazo (paso 7), comparar el brazo con
RViz y medir la escala (paso 8), grabar las rutinas, manejar a Milo, y el reto con los otros
grupos (pasos 9 y 10).

## 1. Seguridad, antes de todo

- **En el computador no hay seta de emergencia.** La seta de Milo se lee por un pin de la Jetson;
  un portátil no tiene ese pin. Mientras eso no se resuelva (pendiente P19 de
  [`PENDIENTES.md`](PENDIENTES.md)), **una persona tiene que estar siempre con la mano en el
  corte de los 24 V** cuando el brazo o las ruedas tienen energía.
- **Primera prueba de las ruedas con Milo levantado** (las ruedas en el aire, sobre un cajón).
- **Primera prueba del brazo sin nada alrededor**: nadie dentro de su alcance (1 m desde la
  columna), sin mesa ni objetos cerca.
- Los sliders y «grabar y reproducir» **no revisan choques**: el brazo va a donde se le dice.
- No cortar los 24 V con el brazo estirado sin sostenerlo: sin energía los motores sueltan y el
  brazo cae por su peso.
- Nunca correr `firmware/prueba_exigente.py` con el brazo conectado (mueve todo miles de pasos).

## 2. Preparar el computador (una vez)

```bash
git clone git@github.com:Ivan1721/milo_ws.git ~/milo_ws
```

```bash
cd ~/milo_ws && git checkout integracion
```

```bash
./robot.sh imagen
```

`./robot.sh imagen` arma la imagen de Docker (tarda: baja ROS 2, MoveIt, PyTorch y los drivers).
Hay que repetirlo solo si cambia algo de la carpeta `docker/`.

Los modelos de visión que usa el robot real ya vienen en el repositorio
(`ros2_ws/modelos/objetos/best.pt` para los objetos y `ros2_ws/modelos/bolsa/best.pt` para las
asas de las bolsas).

Permisos de los aparatos USB (una vez; pide la clave de administrador): seguir
[`docker/udev/README.md`](../docker/udev/README.md). Lo indispensable es la regla de la cámara
(`99-gemini.rules`); sin ella la cámara se ve pero no se puede abrir.

**Tiene que pasar:** `docker images | grep milo` muestra `milo   humble`.

## 3. Enchufar y ver qué hay: `./robot.sh sensores`

Enchufar al computador: el USB de las **ruedas** (hoverboard), el del **lidar**, el del **Arduino
del brazo** y el de la **cámara de la pinza**. El lidar, **directo al computador** (en un hub sin
fuente propia se cae cuando arranca su motor). Encender la placa de las ruedas.

```bash
./robot.sh sensores
```

Muestra una tabla como esta y **guarda los puertos** en `docker/puertos.env`; desde ahí todos los
demás comandos los usan solos (no hace falta escribir `HOVER=... LIDAR=...` ni instalar reglas
para los puertos serie):

```text
  Qué                             Dónde está
  ------------------------------  ----------------------------------------
  OK Ruedas (hoverboard)          /dev/serial/by-path/pci-0000:00:14.0-usb-0:1:1.0-port0
  OK Lidar (RPLIDAR C1)           /dev/serial/by-path/pci-0000:00:14.0-usb-0:2:1.0-port0
  OK Arduino del brazo            /dev/serial/by-path/pci-0000:00:14.0-usb-0:3:1.0-port0
  OK Cámara de la pinza (Gemini)  /dev/bus/usb/002/004
  -- Webcam                       no hay (opcional)
  OK Control de Xbox              /dev/input/js0
```

Cómo los reconoce: las ruedas y el lidar usan dos adaptadores USB **idénticos**, así que el
programa escucha cada puerto: la placa de las ruedas habla sola y el lidar contesta cuando se le
pregunta quién es. Al Arduino del brazo lo reconoce por su chip **sin abrir el puerto** (abrirlo
lo reiniciaría y perdería la cuenta de pasos).

**Automático:** `./robot.sh probar sensores` hace lo mismo y lo anota.

**Tiene que pasar:** `OK` en las cuatro primeras filas. Los puertos se guardan por **enchufe
físico**: si después cambias un cable de enchufe, correr `./robot.sh sensores` otra vez.

**Si no:** cada fila `--` dice la causa más probable (placa apagada, hub sin fuente, cable).
`(SIN PERMISO)` en la cámara = falta la regla udev del paso 2.
**(Sin probar en el robot:** la tabla se probó sin nada enchufado; la detección de ruedas y lidar
es la misma que ya usa `./robot.sh equipo`.)

## 4. Control de Xbox

Conectar el control al computador (USB o Bluetooth). **Milo con las ruedas en el aire.**

```bash
./robot.sh xbox
```

Es el teleop del equipo (el mismo del ícono «MILO teleop» de la Jetson), con brazo y ruedas:

| Control | Qué hace |
|---|---|
| **RT** apretado + joystick derecho | mueve la articulación elegida del brazo y la garra |
| **A** | pasa a la siguiente articulación (J1 → … → J6 → J1) |
| **LB** apretado + joystick izquierdo | ruedas: adelante/atrás y girar |
| **Y** | con el brazo quieto: «aquí es el cero» (calibrar, paso 7) |
| **B** | parar todo |

RT y LB son «hombre muerto»: al soltarlos, eso se detiene. El detalle de la ventana y de la garra
está en [`firmware/README.md`](../firmware/README.md#control-de-xbox-el-driver-del-equipo).
Para probar solo el brazo: `./robot.sh xbox solo_brazo`.

**Automático (solo los botones):** `./robot.sh probar xbox` pide apretar A y comprueba que llegue.
Que las ruedas y el brazo respondan se mira a mano, como sigue.

**Tiene que pasar:** con LB + joystick las ruedas giran en el aire y paran al soltar LB; con RT +
joystick se mueve **una** articulación, despacio, y para al soltar RT.

**Si no:** «No encontré el hoverboard» = placa apagada. Si el control no hace nada:
`ls /dev/input/js0` tiene que existir. Este comando y `./robot.sh brazo-pc`/`todo` no pueden
correr a la vez: los dos abren el puerto del Arduino.
**(Sin probar en el robot desde el computador;** el equipo lo usa desde la Jetson.)

## 5. Ruedas y lidar

Con Milo en el suelo y espacio libre:

```bash
./robot.sh mapear
```

Levanta las ruedas, el lidar y el programa que arma el mapa (el stack del equipo de navegación),
y abre RViz. A los 20 s revisa solo si de verdad llegan datos y lo dice en la misma terminal.
Para repetir la revisión cuando quieras, en otra terminal:

```bash
./robot.sh revisar
```

**Automático:** `./robot.sh probar ruedas-lidar` levanta lo mismo sin RViz, espera 20 s, hace la
revisión y lo cierra. Las ruedas no reciben ninguna orden.

**Tiene que pasar:** cuatro líneas `OK`: ruedas (`/base/odom`), lidar (`/scan`), filtro
(`/scan_filtered`) y mapa (`map → odom`). En RViz se ven los puntos del lidar dibujando las
paredes. Para manejar: `./robot.sh equipo teleop` (Xbox: LB + joystick; o teclado). Para guardar
el mapa, antes de cerrar: `./robot.sh equipo mapa <nombre>` (queda en `jetson/mapas/`).

Después, a mano, con Milo en el suelo y 2 m libres por delante (en otra terminal,
`./robot.sh shell`):

1. **Distancia de las ruedas.** Marcar en el suelo dónde está la rueda, mirar dónde cree Milo que
   está:

   ```bash
   ros2 topic echo --once /base/odom --field pose.pose.position
   ```

   Avanzar ~1 m con el control (LB + joystick) o el teclado y repetir el comando. **Tiene que
   pasar:** la diferencia en `x` es la que se mide con una huincha, con menos de 5 cm de error.
   Si da el doble o la mitad, el radio de rueda o la calibración del hoverboard están mal
   (`externos/milo_base_driver/config/hoverboard_calibracion.yaml`, del equipo de navegación).
2. **Giro.** Girar una vuelta entera sobre sí mismo despacio: en RViz el robot tiene que dar una
   vuelta, no más ni menos, y las paredes del lidar quedar quietas en el mapa (si «se arrastran»
   al girar, la odometría del giro está mal).
3. **Lidar.** Poner una caja a 1 m delante de Milo: en RViz los puntos de la caja aparecen a 1 m
   **delante** (el lidar va montado mirando hacia atrás y el URDF ya lo considera; si la caja sale
   atrás, la orientación del `laser` está mal).
4. **Guardar un mapa** de la sala para el paso 9: `./robot.sh equipo mapa <nombre>`.

**Si no:** `./robot.sh revisar` dice qué falta y por qué. Más detalle en
[`jetson/README.md`](../jetson/README.md#problemas-conocidos).

## 6. Cámara de la pinza

Cerrar lo anterior (Ctrl+C). La cámara se puede probar sola, sin ruedas ni brazo:

```bash
./robot.sh camara alineada:=true deteccion:=true modelo:=objetos
```

Abre una ventana con la imagen y los objetos que reconoce el modelo del equipo (9 clases:
`bottle`, `bowl`, `redbull`, `card`, `bag`, `pringles`, `rubik`, `fork`, `spoon`), cada uno con su
distancia.

**Automático:** `./robot.sh probar camara` la abre, mide cuántas imágenes llegan (color y
profundidad, ~30 por segundo) y cuántas detecciones (~10 por segundo), y si hay alguien pide poner
el Red Bull delante y comprueba que aparezca `redbull`.

**Tiene que pasar:** imagen fluida; al poner una lata de Red Bull a 30-60 cm, un recuadro
`redbull` con más de 0,8 y la distancia en metros.

**Si no:** «No encuentro la Gemini» = cable. «Sin permiso» = regla udev (paso 2). Si quedó
colgada de una corrida anterior (`uvc_open failed`): `./robot.sh stop` y de nuevo.

## 7. Brazo: calibrar la pose de arranque

El brazo no tiene sensores de posición: el Arduino solo **cuenta pasos** desde donde estaba al
decirle «aquí es cero». Por eso, cada vez que se enciende (o se desenchufa el USB del Arduino),
hay que dejarlo en la **pose de arranque** y fijar el cero ahí. La pose: el brazo **estirado
hacia adelante**, horizontal, con la pinza apuntando al frente:

![Pose de arranque del brazo real](../ros2_ws/src/andesrobot_arm/docs/figuras/pose_arranque.png)

1. Con los 24 V encendidos y alguien en el corte: llevar el brazo a esa pose con el **control de
   Xbox** (paso 4), una articulación por vez.
2. Con el brazo quieto en la pose: botón **Y** del control («aquí es el cero»). Cerrar el teleop
   (Ctrl+C).
3. Abrir el brazo en el computador:

   ```bash
   ./robot.sh brazo-pc
   ```

   (Si el Arduino del brazo está enchufado a este computador, corre todo aquí. Abre RViz con
   MoveIt, la ventana de **sliders** y la de **grabar y reproducir**.)

Sin control de Xbox: abrir `./robot.sh brazo-pc`, llevar el brazo con los sliders a la pose y
apretar **«Fijar cero aquí»** en la ventana de los sliders (pide confirmar).

**Tiene que pasar:** el brazo de RViz se ve **igual** que el real (estirado al frente) y los
sliders marcan J1 −90°, J2 −90°, J3 0°, J4 90°, J5 90°, J6 0°.

**Si no:** si RViz muestra otra pose, el cero se fijó en otro lugar: repetir. **No tocar «Todo a
cero»** en los sliders: lleva al cero del URDF, que es el brazo hacia arriba (lo levanta 90° de
golpe). Más detalle: [`firmware/README.md`, paso 9](../firmware/README.md#9-dejar-el-brazo-en-su-pose-cero).

## 8. Brazo: mover y grabar las rutinas

**Primero, automático** (con el brazo calibrado o no; no cambia el cero):

```bash
./robot.sh probar brazo
```

Pide confirmar que hay alguien en el corte de energía y mueve cada articulación **3° y de vuelta**,
una por vez, y la garra un poco; después de cada una pregunta si se movió. Sirve para saber que
cada motor, driver y cable funciona antes de usar ROS. **Tiene que pasar:** las seis y la garra
`OK`. Una que no se mueve: revisar su driver TB6600 (luz encendida, cables PUL/DIR,
[`firmware/README.md`, paso 7](../firmware/README.md#7-probar-cada-articulación-una-por-vez)).

Después, con `./robot.sh brazo-pc` abierto y calibrado (paso 7):

1. **Sentido, una articulación a la vez con los sliders:** mover J1 unos 5° y soltar. El brazo real
   y el de RViz tienen que girar **para el mismo lado**. Repetir con J2 … J6 y la garra. Si una
   gira al revés: `invertir: true` (o `false`) en esa articulación de
   `ros2_ws/src/andesrobot_arm/config/brazo_real.yaml`, cerrar y volver a abrir.
2. **Escala, con un transportador** (pendiente desde el 26-nov): mover J1 **30°** con el slider y
   medir cuánto giró de verdad. **Tiene que pasar:** 30° ± 2°. Si giró 15° o 60°, los micropasos
   del TB6600 no son los del yaml (`micropasos`, hoy 8 = interruptores en 1/8): corregir el
   interruptor o el yaml. Repetir con J2 y J3 (las otras usan el mismo cálculo; basta una
   medida cada una si hay tiempo). Anotar en la hoja.
3. **Con MoveIt:** arrastrar la bola de la pinza en RViz unos centímetros; el brazo planifica y
   va (MoveIt sí evita chocar con el propio robot).
4. **Grabar una rutina** (ventana «Grabar y reproducir»): llevar el brazo a cada pose del agarre
   y apretar **Guardar punto** en cada una (arriba del objeto con la garra abierta → bajar →
   cerrar la garra → subir). **REPRODUCIR** lo repite solo. **Guardar archivo** con el nombre del
   objeto.
5. **Guardar pose retraída:** llevar el brazo a una pose recogida (para andar) y apretar ese
   botón, una sola vez.

Para el reto con HRI hacen falta estos archivos en `ros2_ws/rutinas/` (los nombres son los que
manda el orquestador; el Red Bull es **`redbull.yaml`**, el mismo nombre que usa el modelo de
Visión y que manda el orquestador de la integración de Visión, `Computer_Vision-Piero`):

| Archivo | Para qué | Quién lo pide |
|---|---|---|
| `redbull.yaml`, `bottle.yaml`, `bowl.yaml`, `card.yaml`, `fork.yaml`, `spoon.yaml`, `pringles.yaml`, `rubik_cube.yaml`, `cup.yaml` | agarrar ese objeto | `/garra/agarrar` |
| `bag.yaml` | recibir la bolsa de la mano de la persona (cerrar la garra sobre el asa) | `/garra/proceder` |
| `entregar.yaml` (opcional) | estirar el brazo hacia la persona antes de soltar | `/garra/entregar` |
| `retraida.yaml` | la pose recogida (botón «Guardar pose retraída») | todas |

Probar un pedido a mano, como lo haría el orquestador (en otra terminal, `./robot.sh shell`):

```bash
ros2 topic pub --once /garra/agarrar std_msgs/msg/String "{data: redbull}"
```

```bash
ros2 topic echo /garra/tiene_objeto
```

**Tiene que pasar:** el brazo hace la rutina, se recoge y aparece `data: true` (en menos de 60 s,
que es lo que espera el orquestador). Con `/garra/entregar` (`std_msgs/msg/Bool "{data: true}"`)
abre la garra, espera 3 s, publica `true` en `/garra/entregado` y se recoge.
**(Sin probar en el robot:** probado con el Arduino falso.) `true` quiere decir «hice la rutina
entera»: la garra no tiene sensor para saber si de verdad hay algo entre los dedos.

## 9. Todo junto en un comando

Cerrar todo lo anterior. Brazo calibrado (paso 7), Milo en el suelo.

```bash
./robot.sh todo
```

Levanta ruedas + lidar + mapeo del equipo **y** el brazo (MoveIt, sliders, grabar y reproducir,
cámara con detección si está enchufada). Con un mapa ya guardado, para navegar sola:

```bash
./robot.sh todo navegar <mapa>
```

**Tiene que pasar:** `./robot.sh revisar` (otra terminal) da las cuatro líneas `OK` del paso 5;
en RViz el brazo se ve en su pose real mientras Milo se mueve; un pedido de `/garra/agarrar`
(paso 8) funciona igual. Si la parada de la base se activa (`/base/emergency_stop` en `true`), el
brazo también para y rechaza movimientos hasta que se libere (`./robot.sh equipo liberar`).

**Probar la parada** (con alguien en el corte de energía igual): mientras el brazo se mueve (por
ejemplo, reproduciendo una rutina), pedir la parada por software, como la pide el panel del
equipo (en otra terminal, `./robot.sh shell`):

```bash
ros2 topic pub --once /base/emergency_stop/pantalla std_msgs/msg/Bool "{data: true}" --qos-durability transient_local
```

**Tiene que pasar:** las ruedas frenan, el brazo se detiene en el acto y la ventana de los
sliders/rutinas dice que el controlador rechazó la meta. Liberar con `./robot.sh equipo liberar`
y comprobar que el brazo vuelve a aceptar movimientos. (La seta física no existe en el PC: esto
es solo la parada por software.)

Ctrl+C cierra las dos partes (MoveIt tarda unos 15 s en cerrar).
**(Sin probar en el robot:** probado con puertos falsos y el Arduino falso.)

## 10. Con los otros grupos (HRI y Visión)

El mapa de quién le habla a quién está en
[`docs/comunicaciones/README.md`](comunicaciones/README.md). Lo mínimo para juntarlos:

1. **Mismo dominio de ROS.** Milo usa el 7. HRI arranca su contenedor así (en su carpeta):

   ```bash
   ROS_DOMAIN_ID=7 docker compose up -d
   ```

2. Milo arriba con `./robot.sh todo navegar <mapa>` (paso 9).
3. HRI lanza lo suyo (`ros2 launch hri_bringup hri.launch.py`) y empieza el reto con
   `/orquestador/iniciar`. Para seguirlo: `ros2 topic echo /orquestador/estado`.

**Tiene que pasar:** en `/orquestador/estado` aparecen `yendo a ...` / `llego a ...` (Navegación
contesta), `agarrando ...` seguido de `yendo a sala` sin el aviso «Garra no confirmo» (el brazo
contesta) y al final `reto terminado`.

Antes de juntarlos con el robot se puede ensayar la conversación entera **sin el robot**:

```bash
bash ros2_ws/src/andesrobot_arm/scripts/prueba_orquestador.sh
```

Y con la **integración de Visión de Piero** (repo `Computer_Vision-Piero`: su copia del
orquestador, la navegación en Gazebo con los giros de búsqueda, y nuestro brazo en lugar de su
garra simulada):

```bash
bash pruebas/prueba_con_piero.sh
```

El 1-dic-2026 terminó **2/2 entregas y «reto terminado»**: el brazo contestó dos agarres, dos
entregas y la bolsa. La Visión va simulada en esa prueba (la real necesita a alguien frente a la
webcam); por separado, su Visión real arrancó con la webcam del portátil y respondió sus 9 clases.

Lo que todavía depende de los otros grupos (29-nov-2026):

| Qué | De quién |
|---|---|
| Los lugares (`indoor`, `sofa`, `living_room`, `refrigerator`, `cabinet`…) con las coordenadas del mapa **real**; hoy `casa_lugares.yaml` de HRI trae las de la casa simulada | Navegación + HRI |
| Nodos de ROS para personas (registrar la cara, «persona al frente», «personas en el sofá») | Visión |
| Mismos nombres de objetos: el Red Bull ya es `redbull` en la integración de Visión (1-dic), pero el repo de HRI todavía manda `redbull_can`; además HRI espera `rubik_cube` y `cup`, y el modelo dice `rubik` y no tiene `cup` | Visión + HRI |

Mientras falten, el orquestador **no se cae**: espera 30 s en cada uno, avisa y sigue.

## 11. Micrófono y parlantes

Es la parte de HRI (voz). Hay un **borrador** con qué probar y qué anotar, para completar con
ellos: [`prueba_audio_borrador.md`](prueba_audio_borrador.md).

## 12. Apagar

1. Ctrl+C en la terminal donde corre Milo.
2. Llevar el brazo a una pose de reposo (con el control de Xbox) o **sostenerlo con la mano**.
3. Cortar los 24 V. Apagar la placa de las ruedas.
4. `./robot.sh stop` apaga el contenedor.

## 13. Si algo falla

| Síntoma | Causa más probable | Qué hacer |
|---|---|---|
| `./robot.sh sensores` no ve las ruedas | la placa se apagó sola (lo hace a los minutos sin uso) | encenderla y repetir |
| No ve el lidar, o `revisar` dice que no llega `/scan` | lidar en un hub sin fuente | enchufarlo directo al computador |
| El brazo de RViz no coincide con el real | el cero se fijó en otra pose, o se desenchufó el USB del Arduino | repetir el paso 7 |
| «El controlador rechazó la meta» | la parada de la base está activa | `./robot.sh equipo liberar` |
| Una articulación gira al revés que en RViz | `invertir` de esa articulación | `config/brazo_real.yaml` del paquete `andesrobot_arm` |
| El brazo no se mueve y no hay error | 24 V apagados, o el driver TB6600 sin energía | revisar la fuente |
| Al lanzar algo se cierra lo que estaba corriendo | se mezcló `./sim.sh` (dominio 0) con `./robot.sh` (dominio 7): Docker recrea el contenedor | usar solo `./robot.sh` con el robot |
| La cámara da `uvc_open failed` | quedó tomada por una corrida anterior | `./robot.sh stop` y de nuevo |
| Al arrancar muere con «exit 255» | quedó un proceso viejo | `./robot.sh stop` y de nuevo |
| HRI no ve a Milo (o al revés) | dominios distintos | `ROS_DOMAIN_ID=7` en los dos |
| El orquestador dice «Navegacion no responde» | no corre el puente o la navegación | usar `./robot.sh todo navegar <mapa>` (lanza el puente solo) |

## 14. Hoja para anotar

Las filas con **auto** las llena `./robot.sh probar` (copiar del informe); las demás, a mano.

| Paso | Cómo | Fecha | ¿Pasó? | Notas |
|---|---|---|---|---|
| 0. `probar sin-robot`: sin fallas | auto | | | |
| 3. `sensores`: 4 OK | auto | | | |
| 3. Arduino contesta (v5) | auto | | | |
| 4. Xbox: llega el botón A | auto | | | |
| 4. Xbox: ruedas en el aire | a mano | | | |
| 4. Xbox: brazo, una articulación | a mano | | | |
| 5. `revisar`: 4 OK | auto | | | |
| 5. Avanzar 1 m: odometría vs huincha | a mano | | | error: cm |
| 5. Una vuelta: el mapa no se arrastra | a mano | | | |
| 5. Caja a 1 m aparece delante | a mano | | | |
| 6. Cámara: color/profundidad ~30 Hz, detección ~10 Hz | auto | | | |
| 6. Cámara: Red Bull > 0,8 | auto | | | |
| 7. Calibrado: RViz = real | a mano | | | |
| 8. Cada articulación se mueve 3° y vuelve, y la garra | auto | | | |
| 8. Sliders J1…J6 y garra: mismo sentido que RViz | a mano | | | cuáles invertidas: |
| 8. Escala: J1/J2/J3 a 30° medidos con transportador | a mano | | | J1: ° J2: ° J3: ° |
| 8. MoveIt con el marcador | a mano | | | |
| 8. Rutina grabada y reproducida | a mano | | | |
| 8. Pedido `/garra/agarrar` → `true` | a mano | | | |
| 9. `todo`: revisar 4 OK + brazo | a mano | | | |
| 9. Parada de la base detiene ruedas y brazo | a mano | | | |
| 10. Reto con HRI hasta `reto terminado` | a mano | | | |
| 11. Micrófono y parlantes (borrador) | a mano | | | |

## 15. Glosario

- **Contenedor (Docker):** una «caja» con todos los programas ya instalados, igual en cualquier
  computador. El de Milo se llama `milo`; el de HRI, `hri`.
- **Dominio de ROS (`ROS_DOMAIN_ID`):** un número de canal. Los programas de ROS solo se ven entre
  sí si usan el mismo.
- **Tópico:** un canal con nombre por donde un programa publica mensajes y otros los leen
  (por ejemplo `/garra/tiene_objeto`).
- **Acción:** un pedido que tarda (ir a un lugar, mover el brazo): se manda la meta, llegan
  avisos de avance y al final el resultado.
- **RViz:** la ventana 3D donde se ve el robot, el mapa y lo que mide el lidar.
- **MoveIt:** el programa que calcula cómo mover el brazo sin chocar con el propio robot.
- **Sliders:** una ventana con una barra por articulación, para moverlas a mano de a una.
- **Rutina:** una lista de poses del brazo grabadas a mano que después se repite sola.
- **Pose de arranque / cero:** la pose en la que el Arduino cuenta 0 pasos; todo se mide desde ahí.
- **Hombre muerto:** un botón que hay que mantener apretado para que algo se mueva; al soltarlo, para.
- **Seta:** el botón rojo de parada de emergencia.
- **Lidar:** el sensor que gira y mide distancias con un láser; con él se arma el mapa.
- **udev:** la parte de Linux que da permisos y nombres a los aparatos USB.

## 16. Probar cada parte por separado (por grupo)

**En palabras simples:** cuando algo falla en el reto completo, lo primero es probar cada parte
sola, sin las demás. Cada grupo tiene sus comandos para eso. Los del brazo y la navegación se
corren en `~/milo_ws` (con el contenedor `milo`); los de HRI y Visión, en el contenedor y el
repositorio de cada grupo (los suyos no están en este repo: se anotan aquí para tener todo en un
lugar; revisados el 1-dic-2026 en sus repos, HRI en `e4284fa` y Visión de Piero en `ab559dc`).

### 16.1 Brazo (nosotros): control de Xbox, calibración, garra y cámara

| Qué probar | Comando | Notas |
|---|---|---|
| Mover el brazo y la garra con el control | `./robot.sh xbox` (o `./robot.sh xbox solo_brazo`) | RT + joystick derecho; A cambia de articulación; B para todo ([paso 4](#4-control-de-xbox)) |
| Calibrar el cero con el control | llevar el brazo a la pose de arranque y apretar **Y** | [paso 7](#7-brazo-calibrar-la-pose-de-arranque) |
| Calibrar el cero sin control | `./robot.sh brazo-pc`, sliders hasta la pose y **«Fijar cero aquí»** | pide confirmar |
| Que el Arduino conteste (no mueve nada) | `python3 firmware/probar_arduino.py` | dice la versión del firmware (tiene que ser v5) |
| Una articulación sola | `python3 firmware/probar_arduino.py --articulacion 1 --grados 3 --volver` | alguien en el corte de 24 V |
| La garra sola | `python3 firmware/probar_arduino.py --servo 297 240 297` | 297 = abierta, 0 = cerrada |
| Sentido y escala de cada articulación | `./robot.sh brazo-pc` y los sliders | [paso 8](#8-brazo-mover-y-grabar-las-rutinas) |
| Todo el brazo, automático | `./robot.sh probar brazo` | cada articulación 3° y de vuelta; pregunta antes de mover |
| Grabar y repetir una rutina | ventana «Grabar y reproducir» de `./robot.sh brazo-pc` | |
| Un pedido como el del orquestador | `ros2 topic pub --once /garra/agarrar std_msgs/msg/String "{data: redbull}"` | en `./robot.sh shell`; respuesta en `/garra/tiene_objeto` |
| La cámara y el modelo de objetos | `./robot.sh camara alineada:=true deteccion:=true modelo:=objetos` | [paso 6](#6-cámara-de-la-pinza) |
| Sin robot: brazo con Arduino falso y el reto de HRI | `./robot.sh probar sin-robot` | ~4 min |

### 16.2 Interacción (HRI): voz y modelos

Del README de su repositorio (`AndesRobot-Oficial/Human-Robot-Interaction`, sección «Probar cada
avance solo»). Dentro de su contenedor (`docker compose exec hri bash`), en
`~/hri_ws/src/andesrobot_hri`:

| Qué probar | Comando | Qué hacer |
|---|---|---|
| Entender voz libre (Vosk) | `python3 -c "import sys; sys.path.insert(0,'hri_speech'); from hri_speech.stt_engine import escuchar; print(escuchar('libre'))"` | decir «My name is John and I like coffee» |
| Entender una orden | lo mismo con `escuchar('orden')` | decir «Bring me the bowl from the kitchen» |
| Hablar (voz de Milo) | `python3 hri_speech/hri_speech/tts_engine.py` | escuchar la frase de prueba |
| LLM: nombre y bebida | `python3 hri_llm/hri_llm/name_extractor.py --text "Hi, my name is John and I like coffee"` | no hay que hablar |
| BERT: objeto y lugar | `python3 hri_bert/hri_bert/bert_extractor.py "bring me the bowl from the kitchen"` | no hay que hablar |
| Timbre | `python3 hri_speech/hri_speech/timbre_engine.py` (o `... calibrar`) | hacer sonar un timbre |
| Todo HRI, sin los otros grupos | `ros2 launch hri_bringup hri.launch.py simular:=true` y después `ros2 topic pub --once /orquestador/iniciar std_msgs/msg/Bool "{data: true}"` | su simulador contesta por Navegación, Visión y Garra |

Con el micrófono y el parlante de Milo: [`prueba_audio_borrador.md`](prueba_audio_borrador.md).

**La voz de la integración de Visión (Piero).** Su repositorio trae otra prueba de voz más completa,
`vision_hri_nav_ws/Prueba_Voz_Vision_HRI_Milo.md` («Entrega 3 · Parte 2»): una imagen propia
(`milo:humble-voz`, hecha **encima de nuestra** `milo:humble` con Vosk, Piper y sounddevice; suma
unos 100 MB), voz de Piper en inglés y un intérprete por reglas (`dialogo_milo`) en vez del LLM y
el BERT. Sus comandos para probar la voz sola, desde su carpeta `vision_hri_nav_ws`:

| Qué probar | Comando | Probado aquí el 1-dic-2026 |
|---|---|---|
| Armar la imagen y arrancar la voz | `bash scripts/iniciar_voz_milo.sh --fondo` | sí: imagen en ~1 min, `LISTO: voz de Milo activa` |
| Ver qué micrófono y parlante usa | `bash scripts/iniciar_voz_milo.sh --dispositivos` | no |
| El saludo por el parlante | `bash scripts/probar_saludo_milo.sh` | sí: «Hello, I am Milo» y `SEÑAL DETECTADA` |
| Lo que escuchó | `docker logs --tail 50 milo-voz-prueba` | no (nadie habló) |
| El reto por voz (1 o 2 invitados) | `bash scripts/iniciar_reto_voz_milo.sh 1` | no (necesita a alguien que hable y se muestre a la cámara) |
| Cerrar todo | `bash scripts/detener_prueba_milo.sh` | |

Su intérprete, probado con frases escritas (sin micrófono): «My name is Alex and my favorite drink
is water» → `{"nombre": "Alex", "bebida": "water"}`, y «Bring me the Red Bull from the dining
table» → `{"objeto": "red bull", "lugar": "dining table"}`.

**¿Funciona igual en nuestro entorno?** Sí, con dos diferencias de rutas: sus guías suponen
`~/vision_hri_nav_ws` (su carpeta) y `~/robotics_lab/projects/robocup/milo_simulation/milo_ws`
(una copia de nuestro repo fija en un commit del 5-nov). Aquí basta con entrar a su carpeta
(`~/milo_equipos/Computer_Vision-Piero/vision_hri_nav_ws` si se clonó como en
`pruebas/prueba_con_piero.sh`) y, donde su guía hace `cd .../milo_ws`, usar `~/milo_ws` (la rama
`integracion` le sirve: el reto por texto corrió completo con ella). No correr su
`instalar_workspace_milo.sh`: exige esa copia vieja. Lo demás es igual: dominio de ROS 73, la
imagen `milo:humble` nuestra y el contenedor `milo` (su terminal 1 lo recrea en modo simulación
con el dominio 73; cerrar antes cualquier `./robot.sh`). Su «Garra simulada» es la que reemplaza
nuestro brazo: `bash pruebas/prueba_con_piero.sh` lo hace por texto.

### 16.3 Visión (Piero): registro de identidades y objetos

De su repositorio (`pierogiomar070707/Computer_Vision-Piero`, `computer_vision_ws/docs/prueba_a_b.md`).
Se lanzan la cámara (`ros2 run robocup_vision camera_node`), el módulo de personas
(`person_registry`) y el de objetos (`object_search`), y después, en otra terminal:

```bash
ros2 run robocup_vision vision_ab_demo
```

Ahí se escriben órdenes:

| Orden | Qué hace |
|---|---|
| `registrar_id invitado_1 Piero --timeout 60` | registra la cara con ese ID y ese nombre (mostrar el rostro hasta «Registro confirmado») |
| `reconocer invitado_1` / `reconocer ultimo --continuo --timeout 90` | busca esa cara |
| `buscar spoon --timeout 60` | busca un objeto (9 clases del modelo) |
| `localizar_destinatario --timeout 90` | busca a la persona a quien entregarle |

Para ver qué ve: la imagen anotada está en `/vision/person/image_annotated` (caras) y
`/detections/image_annotated` (objetos). Las clases del modelo:
`ros2 service call /vision/list_classes std_srvs/srv/Trigger "{}"`.

**Qué guarda el registro:** la **cara** (un vector de rasgos faciales de OpenCV SFace) y el nombre.
Otras características (color de la ropa) solo están en un prototipo sin ROS
(`ID_detection/person_detector_node.py`, «color del torso»); `/vision/describe_person` de la ficha
de la líder todavía no existe.

### 16.4 Navegación: mapear, ubicar y los waypoints

| Qué probar | Comando | Notas |
|---|---|---|
| Mapear | `./robot.sh mapear` y en otra terminal `./robot.sh teleop` | [paso 5](#5-ruedas-y-lidar) |
| Guardar el mapa | `./robot.sh mapa <nombre>` | queda en `jetson/mapas/` |
| Navegar con un mapa | `./robot.sh nav <nombre>` | metas con «2D Goal Pose» en RViz |
| Ubicar a Milo en el mapa | `./robot.sh ubicar` | con la navegación corriendo; si AMCL se perdió |
| Zonas prohibidas por vidrio | `./robot.sh vidrios <mapa>` | |
| Calibrar las ruedas con un giro | `ros2 run milo_mapeo calibrar_giro` | en `./robot.sh shell`, con el mapeo corriendo |
| ¿Llegan los datos? | `./robot.sh revisar` | ruedas, lidar, filtro y mapa |
| Rearmar la parada | `./robot.sh equipo liberar` | |

**Waypoints (lugares con nombre):** no hay un comando para guardarlos. Los que usa el orquestador
están en el `casa_lugares.yaml` de HRI (y en la copia de Piero), con coordenadas de la **casa
simulada**. Para el mapa real hay que anotarlos a mano, con la navegación corriendo y Milo ubicado:

1. Llevar a Milo a cada lugar (`indoor` o `puerta_sim`, `sofa`, `living_room`, `dining_table`,
   `refrigerator`, `cabinet`, `coffee_table`, `shelf`, `coat_rack`: los que usa `nombres.yaml`),
   mirando hacia donde debe quedar.
2. Leer su posición en el mapa (en `./robot.sh shell`):

   ```bash
   ros2 run tf2_ros tf2_echo map base_footprint
   ```

3. Anotar `nombre: {x: ..., y: ..., yaw: ...}` (yaw en radianes) en el `casa_lugares.yaml` de HRI.
4. Probar cada uno mandando la meta igual que el orquestador:

   ```bash
   ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 2.0}, orientation: {z: 0.0, w: 1.0}}}}"
   ```

   (con los `x`, `y` anotados; la orientación es `z = sin(yaw/2)`, `w = cos(yaw/2)`).

