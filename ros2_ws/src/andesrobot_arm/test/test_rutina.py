"""Pruebas de rutina.py (grabar y reproducir), sin ROS ni ventana.

python3 -m pytest -q test/test_rutina.py
"""
import math

import pytest

from andesrobot_arm.rutina import (
    archivo_de_objeto, cargar, cargar_retraida, con_entrega, con_retraida, guardar,
    guardar_retraida, nuevo_punto, tiempos, tramos)

ABIERTA, CERRADA = 0.016, -0.007


def p(a1, garra, nombre=''):
    return nuevo_punto([a1, 0, 0, 0, 0, 0], garra, nombre)


def test_tramos_agarrar_y_llevar():
    """Arriba, bajar, cerrar en el punto bajo, subir, ir a dejarlo, abrir: el brazo llega a cada
    punto donde cambia la garra antes de moverla."""
    rutina = [p(0.0, ABIERTA, 'arriba'), p(0.1, ABIERTA, 'abajo'), p(0.1, CERRADA, 'cerrar'),
              p(0.0, CERRADA, 'subir'), p(0.5, CERRADA, 'dejar'), p(0.5, ABIERTA, 'soltar')]
    pasos = tramos(rutina, garra_inicial=ABIERTA)
    assert [tipo for tipo, _ in pasos] == ['brazo', 'garra', 'brazo', 'garra']
    assert [q[0] for q in pasos[0][1]] == [0.0, 0.1, 0.1]
    assert pasos[1][1] == CERRADA
    assert [q[0] for q in pasos[2][1]] == [0.0, 0.5, 0.5]
    assert pasos[3][1] == ABIERTA


def test_tramos_sin_cambios_de_garra():
    pasos = tramos([p(0.0, ABIERTA), p(0.2, ABIERTA)], garra_inicial=ABIERTA)
    assert pasos == [('brazo', [[0.0, 0, 0, 0, 0, 0], [0.2, 0, 0, 0, 0, 0]])]


def test_tramos_cambio_pequeno_no_cuenta():
    """Menos de 1 mm de diferencia (ruido de la medición) no es un cambio de garra."""
    pasos = tramos([p(0.0, ABIERTA - 0.0005)], garra_inicial=ABIERTA)
    assert [tipo for tipo, _ in pasos] == ['brazo']


def test_tiempos_acumulados():
    """0 -> 30° -> 30° a 0.1 rad/s: el primer tramo 5.24 s, el segundo (sin moverse) el mínimo."""
    t = tiempos([0] * 6, [[math.radians(30), 0, 0, 0, 0, 0]] * 2, 0.1, minimo=1.0)
    assert t[0] == pytest.approx(math.radians(30) / 0.1)
    assert t[1] == pytest.approx(t[0] + 1.0)


def test_guardar_y_cargar(tmp_path):
    rutina = [p(0.1, ABIERTA, 'arriba'), p(0.2, CERRADA, 'cerrar')]
    ruta = tmp_path / 'r.yaml'
    guardar(ruta, rutina, nota='prueba')
    assert cargar(ruta) == rutina


def test_punto_con_angulos_de_mas():
    with pytest.raises(ValueError):
        nuevo_punto([0] * 7, ABIERTA)


def test_archivo_de_objeto():
    """El nombre viene del orquestador: se normaliza y no puede salirse de la carpeta."""
    assert archivo_de_objeto('/r', 'Red Bull') == '/r/red_bull.yaml'
    assert archivo_de_objeto('/r', '../../etc/passwd') == '/r/etcpasswd.yaml'
    with pytest.raises(ValueError):
        archivo_de_objeto('/r', ' ../ ')


def test_retraida_se_recoge_con_el_objeto(tmp_path):
    """La pose retraída va al final con la garra cerrada del último punto: tramos no la abre."""
    ruta = tmp_path / 'retraida.yaml'
    assert cargar_retraida(ruta) is None
    guardar_retraida(ruta, [0.3, 0, 0, 0, 0, 0])
    rutina = con_retraida([p(0.0, ABIERTA), p(0.1, CERRADA)], cargar_retraida(ruta))
    assert rutina[-1]['nombre'] == 'retraida' and rutina[-1]['garra'] == CERRADA
    pasos = tramos(rutina, garra_inicial=ABIERTA)
    assert [tipo for tipo, _ in pasos] == ['brazo', 'garra', 'brazo']
    assert pasos[-1][1][-1][0] == 0.3
    assert con_retraida([p(0.0, ABIERTA)], None) == [p(0.0, ABIERTA)]


def test_entregar_suelta_al_final():
    """Entregar: el camino se hace SIN soltar (con la garra medida) y el último paso la abre."""
    # Con rutina de entrega grabada con la garra abierta: igual va cerrada hasta el final.
    camino = con_entrega([p(0.5, ABIERTA, 'estirar')], [0.0] * 6, CERRADA, ABIERTA)
    assert [q['garra'] for q in camino] == [CERRADA, ABIERTA]
    pasos = tramos(camino, garra_inicial=CERRADA)
    assert [tipo for tipo, _ in pasos] == ['brazo', 'garra'] and pasos[-1][1] == ABIERTA
    # Sin rutina: abre donde está.
    aqui = con_entrega([], [0.2, 0, 0, 0, 0, 0], CERRADA, ABIERTA)
    assert [q['angulos'][0] for q in aqui] == [0.2, 0.2] and aqui[-1]['garra'] == ABIERTA
