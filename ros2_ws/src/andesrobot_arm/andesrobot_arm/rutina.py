"""Cuentas de "grabar y reproducir" (rutina_node), sin ROS ni ventana, para poder probarlas.

En palabras simples: en vez de que la visión diga dónde está el objeto, una persona lleva el brazo
a mano (con los sliders o con el marcador de MoveIt) por las poses que hacen falta (arriba del
objeto, bajar, cerrar la garra, subir, dejarlo...) y en cada una aprieta "Guardar punto". Cada
punto guarda los 6 ángulos del brazo y la apertura de la garra. Después "Reproducir" hace lo mismo
solo:

  1. Agrupa los puntos en TRAMOS (`tramos`): una serie de puntos seguidos con la garra igual es una
     sola trayectoria del brazo (pasa por todos sin parar); cuando en un punto la garra cambia, el
     brazo primero llega a ese punto y recién ahí se abre o cierra la garra.
  2. A cada trayectoria le pone tiempos (`tiempos`): cada tramo entre dos puntos dura lo que tarde
     la articulación que más se mueve a `velocidad` rad/s (como los sliders), nunca menos de
     `minimo` segundos.

La rutina se guarda en un archivo YAML (`guardar`/`cargar`), para repetirla otro día. Ojo: los
ángulos son los del brazo real tal como los cuenta el Arduino; si se enciende en otra pose de
arranque, la rutina queda corrida.

Pedido del orquestador (HRI): el orquestador manda el nombre del objeto (por ejemplo "redbull") y
espera que el brazo avise que lo tiene. `archivo_de_objeto` dice qué archivo buscar
(<carpeta>/redbull.yaml) y `con_retraida` le agrega al final la POSE RETRAÍDA (el brazo recogido,
guardada una sola vez para todos los objetos en <carpeta>/retraida.yaml): el último punto copia la
garra del anterior, así el brazo se recoge sin soltar el objeto. Recién ahí se avisa "listo".

Entregar (también lo pide el orquestador): `con_entrega` arma los puntos para soltar el objeto en
la mano de la persona: la rutina <carpeta>/entregar.yaml si existe (por ejemplo, estirar el brazo
hacia la persona) o, si no, la pose en la que está el brazo; y al final un punto con el brazo en
ese mismo lugar y la garra ABIERTA.
"""
import os
import re

import yaml

from andesrobot_arm.sliders import duracion

ARTICULACIONES = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
# Diferencia de apertura (por dedo, en m) a partir de la cual se considera que la garra cambió.
UMBRAL_GARRA = 0.001


def nuevo_punto(angulos, garra, nombre=''):
    """Un punto de la rutina: 6 ángulos [rad], apertura de la garra [m por dedo] y un nombre."""
    if len(angulos) != len(ARTICULACIONES):
        raise ValueError(f'hacen falta {len(ARTICULACIONES)} ángulos, llegaron {len(angulos)}')
    return {'nombre': nombre, 'angulos': [float(a) for a in angulos], 'garra': float(garra)}


def tramos(puntos, garra_inicial):
    """Lista de pasos para reproducir: ('brazo', [ángulos, ...]) o ('garra', apertura).

    `garra_inicial` es la apertura actual (medida), para saber si el primer punto ya la cambia."""
    pasos, seguidos, garra = [], [], garra_inicial
    for p in puntos:
        seguidos.append(p['angulos'])
        if abs(p['garra'] - garra) > UMBRAL_GARRA:
            pasos.append(('brazo', seguidos))
            pasos.append(('garra', p['garra']))
            seguidos, garra = [], p['garra']
    if seguidos:
        pasos.append(('brazo', seguidos))
    return pasos


def tiempos(inicio, poses, velocidad, minimo=1.0):
    """Tiempo [s, desde el comienzo] en que la trayectoria llega a cada una de `poses`, partiendo
    de `inicio` (los ángulos actuales)."""
    t, antes, salida = 0.0, inicio, []
    for q in poses:
        t += duracion(antes, q, velocidad, minimo)
        salida.append(t)
        antes = q
    return salida


def guardar(ruta, puntos, nota=''):
    with open(ruta, 'w') as archivo:
        yaml.safe_dump({'nota': nota, 'articulaciones': ARTICULACIONES, 'puntos': puntos},
                       archivo, allow_unicode=True, sort_keys=False)


def archivo_de_objeto(carpeta, objeto):
    """Ruta de la rutina de un objeto: minúsculas, espacios a '_' y solo letras, números, '_' y
    '-' (el nombre llega de otro programa: que no pueda salirse de la carpeta con '../')."""
    nombre = re.sub(r'[^a-z0-9_-]', '', objeto.strip().lower().replace(' ', '_'))
    if not nombre:
        raise ValueError(f'nombre de objeto vacío o inválido: {objeto!r}')
    return os.path.join(carpeta, nombre + '.yaml')


def con_retraida(puntos, retraida):
    """`puntos` más un punto final en la pose retraída (6 ángulos) con la garra del último punto
    (si la rutina terminó con el objeto agarrado, se recoge con él). Sin `retraida`, igual."""
    if not retraida or not puntos:
        return list(puntos)
    return list(puntos) + [nuevo_punto(retraida, puntos[-1]['garra'], 'retraida')]


def con_entrega(puntos, angulos_ahora, garra_ahora, abierta):
    """Puntos para ENTREGAR: `puntos` (la rutina de entrega; puede venir vacía) y al final la
    garra abierta, sin mover el brazo. Sin rutina, el brazo suelta donde está.

    `garra_ahora` es la apertura medida: la rutina de entrega se recorre con ESA apertura (el
    objeto sigue agarrado hasta el final), no con la que quedó grabada en el archivo."""
    camino = [nuevo_punto(p['angulos'], garra_ahora, p['nombre']) for p in puntos]
    if not camino:
        camino = [nuevo_punto(angulos_ahora, garra_ahora, 'aqui')]
    return camino + [nuevo_punto(camino[-1]['angulos'], abierta, 'soltar')]


def guardar_retraida(ruta, angulos):
    with open(ruta, 'w') as archivo:
        yaml.safe_dump({'articulaciones': ARTICULACIONES,
                        'angulos': [float(a) for a in angulos]}, archivo, sort_keys=False)


def cargar_retraida(ruta):
    """Los 6 ángulos de la pose retraída, o None si el archivo no existe."""
    if not os.path.exists(ruta):
        return None
    with open(ruta) as archivo:
        datos = yaml.safe_load(archivo) or {}
    angulos = datos.get('angulos', [])
    if len(angulos) != len(ARTICULACIONES):
        raise ValueError(f'{ruta}: hacen falta {len(ARTICULACIONES)} ángulos')
    return [float(a) for a in angulos]


def cargar(ruta):
    with open(ruta) as archivo:
        datos = yaml.safe_load(archivo)
    if datos.get('articulaciones', ARTICULACIONES) != ARTICULACIONES:
        raise ValueError(f'{ruta}: las articulaciones no son {ARTICULACIONES}')
    return [nuevo_punto(p['angulos'], p['garra'], p.get('nombre', ''))
            for p in datos.get('puntos', [])]
