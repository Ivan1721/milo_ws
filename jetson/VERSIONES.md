# Milo – versión combinada (27-nov-2026)

Armada desde los zips de ~/Descargas (los "(1)" eran copias idénticas):

| Parte | Fuente | Fecha |
|---|---|---|
| milo_ws (base completa: parches tf2_ros, mapas, mon_seta.py, seta, twist_mux, bt_milo.xml) | milo_ws_20261117_1645.zip | 17-nov 16:45 |
| milo_ws/ros2_ws/src/milo_mapeo: nav2_milo.yaml (controlador DWB), navegacion.launch.py, navegacion.rviz (+ /local_plan), README | milo_ws_nav.zip | 26-nov 16:49 |
| milo_ws/respaldos/nav2_milo_RPP.yaml (versión anterior con Regulated Pure Pursuit) | milo_ws_nav.zip / respaldo_rpp | 26-nov |
| brazo_milo (driver + servo de la garra en pin 9, joystick derecho) | brazo_milo_servo.zip | 25-nov 16:21 |

Descartados por ser versiones anteriores: milo_ws.zip y milo_ws(1).zip (16-nov; traían una carpeta
docker/ que la versión del 17-nov ya no usa: corre directo en la Jetson), brazo_milo.zip (24-nov, sin servo).
Para volver a RPP: copiar respaldos/nav2_milo_RPP.yaml sobre ros2_ws/src/milo_mapeo/config/nav2_milo.yaml.
