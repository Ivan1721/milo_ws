import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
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
    )

    base = Node(
        package='hoverboard_bridge', executable='bridge', name='base_driver_node', output='screen',
        parameters=[
            PathJoinSubstitution([pkg_base, 'config', 'hoverboard_bridge.yaml']),
            {'port': LaunchConfiguration('hoverboard_port'),
             'calibration_file': PathJoinSubstitution(
                 [pkg_base, 'config', 'hoverboard_calibracion.yaml'])},
        ],
    )

    lidar = Node(
        package='rplidar_ros', executable='rplidar_node', name='rplidar_node', output='screen',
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

    # Webcam USB (Logitech C270) -> /webcam/image_raw, se ve en el panel "Camara" de RViz.
    camara = Node(
        package='milo_mapeo', executable='camara', name='camara', output='screen',
        parameters=[{'device': LaunchConfiguration('camera_device')}],
        condition=IfCondition(LaunchConfiguration('camera')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('hoverboard_port',
                              default_value='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('camera_device',
                              default_value='/dev/v4l/by-id/usb-046d_C270_HD_WEBCAM_200901010001-video-index0'),
        rsp,
        base,
        lidar,
        filtro,
        slam,
        rviz,
        aviso,
        camara,
    ])
