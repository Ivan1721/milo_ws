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

    robot_description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([pkg_desc, 'urdf', 'andesrobot.urdf.xacro']),
        ' lock_arm:=true',
    ]), value_type=str)

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description}],
        condition=UnlessCondition(str(SIN_RSP)),   # agregado en milo_ws: ver SIN_RSP arriba
    )

    base = Node(
        package='hoverboard_bridge', executable='bridge', name='base_driver_node', output='screen',
        parameters=[
            PathJoinSubstitution([pkg_base, 'config', 'hoverboard_bridge.yaml']),
            {'port': LaunchConfiguration('hoverboard_port'),
             'calibration_file': PathJoinSubstitution(
                 [pkg_base, 'config', 'hoverboard_calibracion.yaml'])}, *SETA_PC,
        ],
    )

    lidar = Node(
        package='rplidar_ros', executable='rplidar_node', name='rplidar_node', output='screen',
        respawn=True, respawn_delay=3.0,
        parameters=[{'channel_type': 'serial',
                     'serial_port': LaunchConfiguration('lidar_port'),
                     'serial_baudrate': 460800,
                     'frame_id': 'laser',
                     'inverted': False,
                     'angle_compensate': True,
                     'scan_mode': 'Standard'}],
    )

    filtro = Node(
        package='laser_filters', executable='scan_to_scan_filter_chain', name='filtro_lidar',
        output='screen',
        parameters=[PathJoinSubstitution([pkg, 'config', 'filtro_lidar.yaml'])],
    )

    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
        output='screen',
        parameters=[PathJoinSubstitution([pkg, 'config', 'slam_toolbox.yaml'])],
    )

    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
            additional_env=entorno_rviz(),
        arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'mapeo.rviz'])],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    # Ventana emergente: al soltar la seta pregunta si liberar la parada (va con la pantalla).
    aviso = Node(
        package='milo_mapeo', executable='aviso_parada', name='aviso_parada', output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    # Webcam USB (la primera que haya; hoy Logitech C920e) -> /webcam/image_raw, se ve en el panel "Camara" de RViz.
    camara = Node(
        package='milo_mapeo', executable='camara', name='camara', output='screen',
        parameters=[{'device': LaunchConfiguration('camera_device')}],
        condition=IfCondition(LaunchConfiguration('camera')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('hoverboard_port',
                              default_value='/dev/milo_ruedas'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/milo_lidar'),
        DeclareLaunchArgument('rviz', default_value='false'),
        # MILO_CAMARA (agregado en milo_ws): "./robot.sh todo" la pone en false si la Gemini de la
        # pinza está enchufada, porque también es una webcam UVC y 'auto' podría tomarla.
        DeclareLaunchArgument('camera', default_value=os.environ.get('MILO_CAMARA', 'true')),
        DeclareLaunchArgument('camera_device',
                              default_value='auto'),
        rsp,
        base,
        lidar,
        filtro,
        slam,
        rviz,
        aviso,
        camara,
    ])
