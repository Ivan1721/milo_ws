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

**Tiene que pasar:** cuatro líneas `OK`: ruedas (`/base/odom`), lidar (`/scan`), filtro
(`/scan_filtered`) y mapa (`map → odom`). En RViz se ven los puntos del lidar dibujando las
paredes. Para manejar: `./robot.sh equipo teleop` (Xbox: LB + joystick; o teclado). Para guardar
el mapa, antes de cerrar: `./robot.sh equipo mapa <nombre>` (queda en `jetson/mapas/`).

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

Con `./robot.sh brazo-pc` abierto y calibrado:

1. **Una articulación a la vez con los sliders:** mover J1 unos 5° y soltar. El brazo real y el
   de RViz tienen que girar para el mismo lado y lo mismo. Repetir con J2 … J6 y la garra.
2. **Con MoveIt:** arrastrar la bola de la pinza en RViz unos centímetros; el brazo planifica y
   va (MoveIt sí evita chocar con el propio robot).
3. **Grabar una rutina** (ventana «Grabar y reproducir»): llevar el brazo a cada pose del agarre
   y apretar **Guardar punto** en cada una (arriba del objeto con la garra abierta → bajar →
   cerrar la garra → subir). **REPRODUCIR** lo repite solo. **Guardar archivo** con el nombre del
   objeto.
4. **Guardar pose retraída:** llevar el brazo a una pose recogida (para andar) y apretar ese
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

| Paso | Fecha | ¿Pasó? | Notas |
|---|---|---|---|
| 3. `sensores`: 4 OK | | | |
| 4. Xbox: ruedas en el aire | | | |
| 4. Xbox: brazo, una articulación | | | |
| 5. `revisar`: 4 OK | | | |
| 6. Cámara: Red Bull > 0,8 | | | |
| 7. Calibrado: RViz = real | | | |
| 8. Sliders J1…J6 y garra | | | |
| 8. MoveIt con el marcador | | | |
| 8. Rutina grabada y reproducida | | | |
| 8. Pedido `/garra/agarrar` → `true` | | | |
| 9. `todo`: revisar 4 OK + brazo | | | |
| 9. Parada de la base detiene el brazo | | | |
| 10. Reto con HRI hasta `reto terminado` | | | |
| 11. Micrófono y parlantes (borrador) | | | |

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
