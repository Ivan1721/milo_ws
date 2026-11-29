# BORRADOR · Prueba del micrófono y los parlantes de Milo

> **Esto es un borrador para completar con el grupo de HRI.** La voz es de ellos: los programas,
> los comandos y los valores de aquí salen de leer su repositorio
> (`AndesRobot-Oficial/Human-Robot-Interaction`, commit `e4284fa` del 27-nov-2026), **no de
> haberlo probado**. Nada de esta página se corrió con el micrófono ni los parlantes de Milo. Lo
> que diga «(confirmar con HRI)» es una suposición.

**En palabras simples:** Milo habla por un parlante y escucha por un micrófono. Antes de probar
el reto hay que saber tres cosas, de la más simple a la más completa: (1) el computador **ve** el
micrófono y el parlante; (2) los programas de voz de HRI **hablan y entienden** por ellos; (3)
sigue funcionando **con Milo andando** (motores, ventiladores y gente alrededor hacen ruido).

## 1. Qué hace falta

| Cosa | Para qué | Notas |
|---|---|---|
| Micrófono USB | oír al invitado y el timbre | anotar marca y modelo en la hoja del final |
| Parlante (USB o por el conector de audio) | la voz de Milo | con su propio volumen a la vista |
| El contenedor `hri` armado | los programas de voz | `docker compose up -d --build` en su repositorio |
| Modelos de voz bajados | entender lo que se dice | `bash scripts/download_models.sh` (Vosk y BERT) y Ollama con `phi4-mini:3.8b`, según su README |

El contenedor de HRI no abre el micrófono directamente: manda y recibe el sonido por el sistema
de audio del computador (PulseAudio/PipeWire, archivo `docker/asound.conf` de su repositorio).
Por eso el micrófono y el parlante que se usan son **los que el computador tiene elegidos por
defecto**.

## 2. ¿El computador ve el micrófono y el parlante? (sin Docker ni ROS)

En una terminal del computador de Milo:

```bash
pactl list short sources
```

```bash
pactl list short sinks
```

`sources` son las entradas (micrófonos) y `sinks` las salidas (parlantes). Elegir los de Milo
como predeterminados (con el nombre que salió en la lista):

```bash
pactl set-default-source <nombre_del_micrófono>
```

```bash
pactl set-default-sink <nombre_del_parlante>
```

Grabar 5 segundos hablando a un metro y escucharlo:

```bash
arecord -d 5 -f cd /tmp/prueba_mic.wav
```

```bash
aplay /tmp/prueba_mic.wav
```

**Tiene que pasar:** se oye la propia voz, clara, sin cortes ni saturada (sin «raspar»).

**Si no:** no se oye nada = el predeterminado es otro aparato (repetir los `set-default`), o el
volumen de entrada está en cero (`pactl set-source-volume @DEFAULT_SOURCE@ 80%`). Se oye saturado
= bajar ese volumen.

## 3. Parlante con la voz de Milo

Dentro del contenedor de HRI (`docker compose exec hri bash`), en `~/hri_ws/src/andesrobot_hri`:

```bash
python3 hri_speech/hri_speech/tts_engine.py
```

Dice una frase de prueba. Y por ROS, con todo HRI lanzado
(`ros2 launch hri_bringup hri.launch.py simular:=true`), en otra terminal del contenedor:

```bash
ros2 topic pub --once /hri/say std_msgs/msg/String "{data: 'Hello, I am Milo'}"
```

```bash
ros2 topic echo /hri/hablando
```

**Tiene que pasar:** se oye la frase; `/hri/hablando` pasa a `true` mientras habla y vuelve a
`false` al terminar (el orquestador espera ese `false` para seguir; si no llega, se queda hasta
60 s en cada frase).

**Para anotar:** ¿se entiende a 1 m, a 2 m y a 3 m, con Milo encendido? La voz se cambia en
`hri_speech/config/voz.yaml` (`voz: mb-us1` es la de Martha; para Milo su README menciona
`en-us`) (confirmar con HRI cuál queda).

## 4. Micrófono con el programa que entiende

Sin ROS, dentro del contenedor (el comando es el de su README):

```bash
python3 -c "import sys; sys.path.insert(0,'hri_speech'); from hri_speech.stt_engine import escuchar; print(escuchar('libre'))"
```

Decir: *«My name is John and I like coffee»*. Con `escuchar('orden')`: *«Bring me the bowl from
the kitchen»*.

Por ROS, con HRI lanzado:

```bash
ros2 topic pub --once /hri/escuchar std_msgs/msg/String "{data: libre}"
```

```bash
ros2 topic echo /hri/speech_text
```

**Tiene que pasar:** aparece el texto de lo que se dijo. El programa deja de escuchar tras 1,5 s
de silencio o a los 15 s como máximo (`pausa_s` y `limite_s` de `voz.yaml`).

**Para anotar** (5 intentos de cada uno; cuántos entendió bien):

| Frase | A 0,5 m | A 1 m | A 2 m | Con Milo andando |
|---|---|---|---|---|
| «My name is John and I like coffee» | /5 | /5 | /5 | /5 |
| «Bring me the red bull from the refrigerator» | /5 | /5 | /5 | /5 |
| «Bring me the bowl from the kitchen» | /5 | /5 | /5 | /5 |

## 5. Que Milo no se escuche a sí mismo

El programa que escucha (`stt_node`) también lee `/hri/hablando`: es para no tomar como voz del
invitado lo que sale del parlante (confirmar con HRI cómo lo usa: si pausa o si descarta).

**Prueba:** hacerle decir una frase larga (`/hri/say`) y pedirle que escuche (`/hri/escuchar`)
mientras todavía habla.

**Tiene que pasar:** en `/hri/speech_text` **no** aparece la frase que dijo Milo.

**Si no:** alejar el parlante del micrófono o apuntarlos en direcciones distintas; bajar el
volumen del parlante.

## 6. El timbre

```bash
python3 hri_speech/hri_speech/timbre_engine.py
```

(`... calibrar` para ajustarlo al ruido del lugar). Por ROS:

```bash
ros2 topic pub --once /hri/timbre/activar std_msgs/msg/Bool "{data: true}"
```

```bash
ros2 topic echo /hri/doorbell_detected
```

Hacer sonar el timbre (o un video de un timbre desde un teléfono).

**Tiene que pasar:** `data: true` cuando suena, y **no** cuando alguien habla, aplaude o se
mueve una silla. Los umbrales están en `voz.yaml` (`f_min` 400 Hz, `f_max` 3000 Hz,
`db_sobre_ruido` 10, `duracion_min` 0,3 s).

**Para anotar:** de 5 timbres, cuántos detectó; en 2 minutos de conversación normal, cuántas
veces se disparó solo.

## 7. Con Milo encendido y moviéndose

Repetir los pasos 4 y 6 con los 24 V del brazo encendidos (los motores zumban aunque estén
quietos), con las ruedas andando y con el ventilador del computador a tope.

**Para anotar:** si baja lo que entiende, y qué ayudó (acercar el micrófono a la cabeza de Milo,
alejarlo de los motores, un micrófono direccional, subir `db_sobre_ruido`).

## 8. Todo HRI sin los otros grupos

```bash
ros2 launch hri_bringup hri.launch.py simular:=true
```

```bash
ros2 topic pub --once /orquestador/iniciar std_msgs/msg/Bool "{data: true}"
```

Con `simular:=true` su simulador contesta por Navegación, Visión y Garra: es la prueba de que la
voz sola funciona de punta a punta (timbre, nombre y bebida, orden, presentar, bolsa).
`ros2 topic echo /orquestador/estado` muestra en qué paso va.

## 9. Preguntas abiertas para HRI

- ¿Qué micrófono y qué parlante van montados en Milo, y dónde? (cabeza, base, a qué distancia
  entre sí)
- ¿El computador de la voz es el mismo portátil que lleva el brazo y la navegación? Si es el
  mismo, Ollama (el modelo `phi4-mini`) comparte procesador y tarjeta gráfica con MoveIt y YOLO:
  falta medir si alcanza.
- ¿Qué voz queda para Milo (`voz.yaml`)? Las frases dicen «I am Martha» (`frases.yaml`).
- ¿Hace falta internet durante el reto? (Vosk, BERT y Ollama corren en el computador; confirmar
  que nada baja modelos al arrancar.)
- ¿Qué pasa si no entiende después de los 3 intentos? (hoy sigue con el nombre «friend»)

## 10. Hoja para anotar

| Dato | Valor |
|---|---|
| Fecha y lugar | |
| Micrófono (marca, modelo, dónde va montado) | |
| Parlante (marca, modelo, dónde va montado) | |
| Paso 2: se graba y se oye | |
| Paso 3: la voz se entiende a 1 / 2 / 3 m | |
| Paso 4: frases entendidas (tabla) | |
| Paso 5: Milo no se escucha a sí mismo | |
| Paso 6: timbres detectados / falsos | |
| Paso 7: con motores y ruedas | |
| Paso 8: reto de HRI solo, hasta el final | |

## Glosario

- **STT** (*speech to text*): el programa que convierte lo que se dice en texto (aquí, Vosk).
- **TTS** (*text to speech*): el que convierte texto en voz (aquí, espeak-ng).
- **LLM / BERT:** los modelos que entienden el texto: uno saca el nombre y la bebida, el otro el
  objeto y el lugar de una orden.
- **PulseAudio / PipeWire:** el sistema de sonido del computador; decide qué micrófono y qué
  parlante usa cada programa.
- **Predeterminado (*default*):** el micrófono o parlante que se usa si un programa no elige otro.
- **Saturar:** grabar tan fuerte que el sonido se deforma.
