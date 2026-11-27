import os
from pathlib import Path

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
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
    return LaunchDescription([
        Node(
            package='rviz2', executable='rviz2', output='screen',
            additional_env=entorno_rviz(),
            arguments=['-d', PathJoinSubstitution(
                [FindPackageShare('milo_mapeo'), 'rviz', 'mapeo.rviz'])],
        ),
    ])
