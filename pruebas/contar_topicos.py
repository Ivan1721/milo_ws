#!/usr/bin/env python3
"""Cuenta cuántos mensajes llegan por unos tópicos durante unos segundos (para probar_milo.sh).

En palabras simples: que un programa esté abierto no quiere decir que funcione. Esta herramienta
escucha los tópicos que se le dan y dice a cuántos mensajes por segundo (Hz) llegan. Si se le pide
`--buscar TEXTO`, además dice si algún mensaje de texto (std_msgs/String) traía ese texto: así se
comprueba, por ejemplo, que la cámara vio un «redbull».

Corre DENTRO del contenedor (necesita ROS). probar_milo.sh se la pasa por la entrada estándar:
    docker exec -i milo bash -ic 'python3 - --segundos 5 /arm/seta:std_msgs/msg/Bool' \
        < contar_topicos.py

Uso:  contar_topicos.py [--segundos N] [--buscar TEXTO] tópico:tipo [tópico:tipo ...]
      tipo como en ros2 (sensor_msgs/msg/Image). Escucha con QoS "best effort", que recibe tanto
      de publicadores confiables como no confiables (las cámaras usan best effort).
Imprime una línea por tópico:  HZ <tópico> <Hz>   y, con --buscar,  ENCONTRADO <tópico> si|no
"""
import argparse
import importlib
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data


def tipo_de(texto):
    paquete, carpeta, nombre = texto.split('/')
    return getattr(importlib.import_module(f'{paquete}.{carpeta}'), nombre)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--segundos', type=float, default=5.0)
    ap.add_argument('--buscar', default='')
    ap.add_argument('topicos', nargs='+')
    a = ap.parse_args()
    rclpy.init()
    nodo = rclpy.create_node('contar_topicos')
    cuenta, visto = {}, {}
    for par in a.topicos:
        topico, tipo = par.split(':')
        cuenta[topico], visto[topico] = 0, False

        def al_llegar(msg, t=topico):
            cuenta[t] += 1
            if a.buscar and a.buscar in str(getattr(msg, 'data', '')):
                visto[t] = True
        nodo.create_subscription(tipo_de(tipo), topico, al_llegar, qos_profile_sensor_data)
    fin = time.time() + a.segundos
    while time.time() < fin:
        rclpy.spin_once(nodo, timeout_sec=0.1)
    for topico, n in cuenta.items():
        print(f'HZ {topico} {n / a.segundos:.1f}')
        if a.buscar:
            print(f"ENCONTRADO {topico} {'si' if visto[topico] else 'no'}")
    nodo.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
