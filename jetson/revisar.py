#!/usr/bin/env python3
"""Revisa que el mapeo o la navegación de MILO estén andando DE VERDAD (agregado en milo_ws).

Que los procesos estén abiertos no alcanza: el 27-nov-2026, con el lidar en un hub USB sin fuente,
el driver del lidar quedó abierto pero mudo (el hub se cayó al arrancar el motor), slam_toolbox
nunca hizo el mapa y RViz se veía vacío sin ningún error a la vista. Este programa escucha unos
segundos y dice, línea por línea, qué llega y qué no:

  ruedas  /base/odom       lo publica hoverboard_bridge (necesita la placa ENCENDIDA)
  lidar   /scan            lo publica rplidar_node
  filtro  /scan_filtered   el scan sin el punto ciego trasero (lo usa slam_toolbox)
  mapa    TF map -> odom   lo publica slam_toolbox (mapeo) o AMCL (navegación) al tener scans

Uso (con el mapeo o la navegación ya lanzados):
    ./robot.sh revisar            en el PC (lo corre dentro del contenedor)
    python3 jetson/revisar.py     en la Jetson, con ROS cargado
Sale con 0 si todo llega y con 1 si falta algo. --espera N cambia los segundos que escucha.
"""
import argparse
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

AYUDA = {
    'ruedas': 'hoverboard apagado (se apaga solo a los minutos sin uso), puerto equivocado '
              'o cable',
    'lidar': 'el lidar no manda datos: enchúfalo DIRECTO al PC (un hub sin fuente se cae '
             'cuando arranca el motor) y vuelve a lanzar',
    'filtro': 'llega /scan pero no /scan_filtered: revisar el nodo filtro_lidar',
    'mapa': 'slam_toolbox/AMCL todavía no publica map -> odom (en navegación falta la pose '
            'inicial: ./robot.sh ubicar)',
}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--espera', type=float, default=8.0, help='segundos escuchando (8)')
    a = ap.parse_args()

    rclpy.init()
    nodo = rclpy.create_node('revisar_milo')
    cuenta = {'ruedas': 0, 'lidar': 0, 'filtro': 0}
    puntos = {'lidar': 0}

    def al_scan(m):
        cuenta['lidar'] += 1
        # Lecturas válidas del último scan (un lidar tapado o parado manda todo inf/0).
        puntos['lidar'] = sum(1 for r in m.ranges if m.range_min < r < m.range_max)

    nodo.create_subscription(Odometry, '/base/odom', lambda m: cuenta.__setitem__(
        'ruedas', cuenta['ruedas'] + 1), 10)
    nodo.create_subscription(LaserScan, '/scan', al_scan, qos_profile_sensor_data)
    nodo.create_subscription(LaserScan, '/scan_filtered', lambda m: cuenta.__setitem__(
        'filtro', cuenta['filtro'] + 1), qos_profile_sensor_data)
    tf = Buffer()
    TransformListener(tf, nodo)

    print(f'[revisar] Escuchando {a.espera:.0f} s...')
    fin = time.time() + a.espera
    while time.time() < fin:
        rclpy.spin_once(nodo, timeout_sec=0.1)
    hay_mapa = tf.can_transform('map', 'odom', rclpy.time.Time())

    filas = [
        ('ruedas', cuenta['ruedas'] > 0, f"/base/odom a {cuenta['ruedas'] / a.espera:.0f} Hz"),
        ('lidar', cuenta['lidar'] > 0 and puntos['lidar'] > 0,
         f"/scan a {cuenta['lidar'] / a.espera:.0f} Hz, {puntos['lidar']} puntos válidos"),
        ('filtro', cuenta['filtro'] > 0, f"/scan_filtered a {cuenta['filtro'] / a.espera:.0f} Hz"),
        ('mapa', hay_mapa, 'TF map -> odom'),
    ]
    todo = True
    sin_lidar = not filas[1][1]
    for nombre, bien, detalle in filas:
        print(f"  {'OK   ' if bien else 'FALLA'} {nombre:7s} {detalle}")
        if not bien:
            todo = False
            # Sin lidar, el filtro y el mapa fallan por arrastre: la causa es una sola.
            if sin_lidar and nombre in ('filtro', 'mapa'):
                print('        -> depende del lidar')
            else:
                print(f'        -> {AYUDA[nombre]}')
    print('[revisar] ' + ('Todo llega: MILO está listo.' if todo else
                          'FALTA algo de lo de arriba: así no se puede mapear ni navegar.'))
    nodo.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if todo else 1)


if __name__ == '__main__':
    main()
