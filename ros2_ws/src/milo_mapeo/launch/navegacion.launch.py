"""Navegación autónoma de MILO físico sobre un mapa guardado (AMCL + Nav2), lugar CON VIDRIOS.

Lo lanza `./robot.sh navegar <mapa>`. Reemplaza al mapeo (no corre slam_toolbox: el mapa es fijo).
  base + lidar + filtro + URDF  (igual que mapeo.launch.py)
  map_server (<mapa>.yaml) + AMCL ............................... localización: TF map -> odom
  mapa_vidrio_server (<mapa>_keepout.yaml) + costmap_filter_info .. zonas prohibidas por vidrio
  planner + controller (RPP 0.6 m/s; DWB 0.2 m/s para esquivar) + behavior (wait) + bt_navigator (bt_milo.xml)
  velocity_smoother -> collision_monitor -> twist_mux (teleop gana) -> /cmd_vel -> ruedas
Ver config/nav2_milo.yaml para el porqué de cada valor.
"""
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare



def entorno_rviz():
    """RViz con tf2_ros PARCHADO (deadlock de waitForTransform, ver ~/milo_ws/parches/README.md).

    Solo RViz usa la copia parchada (LD_LIBRARY_PATH); si no está compilada, usa la del sistema.
    """
    raiz = Path(os.path.realpath(__file__)).parents[4]          # .../milo_ws
    for lib in (raiz / 'parches/install/tf2_ros/lib',
                Path.home() / 'milo_ws/parches/install/tf2_ros/lib'):
        if (lib / 'libtf2_ros.so').exists():
            return {'LD_LIBRARY_PATH': f"{lib}:{os.environ.get('LD_LIBRARY_PATH', '')}"}
    print('[milo] AVISO: sin tf2_ros parchado, RViz se puede congelar (./robot.sh build)')
    return {}


# AGREGADO EN milo_ws (27-nov-2026), no está en la Jetson: en un PC no existe el pin de la seta
# (gpiochip0 línea 144 de la Jetson) y hoverboard_bridge lo toma como "seta presionada" (falla
# segura), así que las ruedas no se mueven. Con la variable MILO_SETA_LINEA=-1 se desactiva la seta
# física; "../robot.sh equipo ..." del PC la pone sola. Sin la variable no cambia nada.
SETA_PC = ([{'estop_gpio_line': int(os.environ['MILO_SETA_LINEA'])}]
           if os.environ.get('MILO_SETA_LINEA') else [])


# AGREGADO EN milo_ws (29-nov-2026), no está en la Jetson: "./robot.sh todo" del PC corre este
# launch JUNTO con el brazo real (brazo_real.launch.py) en el mismo contenedor. El brazo ya lanza
# su robot_state_publisher con el brazo MÓVIL (lock_arm:=false, lift fijo); si este lanzara el suyo
# (brazo plegado, lock_arm:=true) habría dos publicando las mismas TF y el brazo saltaría entre
# las dos poses. Con MILO_SIN_RSP=1 este no lo lanza. Sin la variable no cambia nada.
SIN_RSP = os.environ.get('MILO_SIN_RSP') == '1'


def generate_launch_description():
    pkg = FindPackageShare('milo_mapeo')
    pkg_desc = FindPackageShare('andesrobot_description')
    pkg_base = FindPackageShare('hoverboard_bridge')
    nav = PathJoinSubstitution([pkg, 'config', 'nav2_milo.yaml'])
    bt = PathJoinSubstitution([pkg, 'config', 'bt_milo.xml'])
    lc = LaunchConfiguration
    flt = lambda n: ParameterValue(lc(n), value_type=float)  # noqa: E731

    robot_description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([pkg_desc, 'urdf', 'andesrobot.urdf.xacro']),
        ' lock_arm:=true',
    ]), value_type=str)

    # --- Hardware (igual que mapeo.launch.py) ---
    hardware = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}],
             condition=UnlessCondition(str(SIN_RSP))),   # agregado en milo_ws: ver SIN_RSP
        Node(package='hoverboard_bridge', executable='bridge', name='base_driver_node',
             output='screen',
             parameters=[PathJoinSubstitution([pkg_base, 'config', 'hoverboard_bridge.yaml']),
                         {'port': lc('hoverboard_port'),
                          'calibration_file': PathJoinSubstitution(
                              [pkg_base, 'config', 'hoverboard_calibracion.yaml'])}, *SETA_PC]),
        Node(package='rplidar_ros', executable='rplidar_node', name='rplidar_node', output='screen',
             respawn=True, respawn_delay=3.0,
             parameters=[{'channel_type': 'serial', 'serial_port': lc('lidar_port'),
                          'serial_baudrate': 460800, 'frame_id': 'laser', 'inverted': False,
                          'angle_compensate': True, 'scan_mode': 'Standard'}]),
        Node(package='laser_filters', executable='scan_to_scan_filter_chain', name='filtro_lidar',
             output='screen',
             parameters=[PathJoinSubstitution([pkg, 'config', 'filtro_lidar.yaml'])]),
        Node(package='milo_mapeo', executable='camara', name='camara', output='screen',
             parameters=[{'device': lc('camera_device')}],
             condition=IfCondition(lc('camera'))),
    ]

    # --- Localización + zonas de vidrio ---
    localizacion = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[nav, {'yaml_filename': lc('mapa')}]),
        Node(package='nav2_map_server', executable='map_server', name='mapa_vidrio_server',
             output='screen', parameters=[nav, {'yaml_filename': lc('mapa_vidrio')}]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server',
             name='costmap_filter_info_server', output='screen', parameters=[nav]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[nav, {'initial_pose': {'x': flt('x'), 'y': flt('y'), 'z': 0.0,
                                                'yaw': flt('yaw')}}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localizacion', output='screen',
             parameters=[{'autostart': True, 'bond_timeout': 10.0,
                          'node_names': ['map_server', 'mapa_vidrio_server',
                                         'costmap_filter_info_server', 'amcl']}]),
    ]

    # --- Nav2 ---
    a_nav = [('cmd_vel', '/cmd_vel_nav')]
    navegacion = [
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[nav], remappings=a_nav),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[nav]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[nav], remappings=a_nav),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[nav, {'default_nav_to_pose_bt_xml': bt}]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=[nav],
             remappings=[('cmd_vel', '/cmd_vel_nav'), ('cmd_vel_smoothed', '/cmd_vel_suave')]),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', output='screen', parameters=[nav]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navegacion', output='screen',
             parameters=[{'autostart': True, 'bond_timeout': 10.0,
                          'node_names': ['controller_server', 'planner_server',
                                         'behavior_server', 'bt_navigator',
                                         'velocity_smoother', 'collision_monitor']}]),
        Node(package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
             parameters=[PathJoinSubstitution([pkg, 'config', 'twist_mux.yaml'])],
             remappings=[('cmd_vel_out', '/cmd_vel')]),
    ]

    pantalla = [
        Node(package='rviz2', executable='rviz2', output='screen',
            additional_env=entorno_rviz(),
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'navegacion.rviz'])],
             condition=IfCondition(lc('rviz'))),
        Node(package='milo_mapeo', executable='aviso_parada', name='aviso_parada',
             output='screen', condition=IfCondition(lc('rviz'))),
    ]

    args = [
        DeclareLaunchArgument('mapa', description='ruta al .yaml del mapa'),
        DeclareLaunchArgument('mapa_vidrio', description='ruta al <mapa>_keepout.yaml'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('hoverboard_port',
                              default_value='/dev/milo_ruedas'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/milo_lidar'),
        DeclareLaunchArgument('rviz', default_value='false'),
        # Cámara apagada por defecto en navegación: su hub USB se cayó (17-11-2026) y arrastró al
        # adaptador del hoverboard; y el panel de imagen congelaba RViz.
        DeclareLaunchArgument('camera', default_value='false'),
        DeclareLaunchArgument(
            'camera_device',
            default_value='auto'),
    ]
    return LaunchDescription(args + hardware + localizacion + navegacion + pantalla)
