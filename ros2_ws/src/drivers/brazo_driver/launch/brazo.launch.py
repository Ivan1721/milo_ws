"""Teleop de Milo: brazo + garra + ruedas (ruedas:=false para solo el brazo)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('brazo_driver'), 'config',
                          'brazo_driver.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('ruedas', default_value='true',
                              description='true: el joystick izquierdo + LB mueve las ruedas'),
        # seta_linea: línea de gpiochip0 donde está la seta de emergencia (144 = pin 7 de la
        # Jetson). En un PC no existe ese pin y el driver lo tomaría como "seta presionada" (falla
        # segura): con seta_linea:=-1 se desactiva (queda solo el botón B para parar).
        DeclareLaunchArgument('seta_linea', default_value='144',
                              description='línea GPIO de la seta; -1 = sin seta (PC)'),
        Node(package='brazo_driver', executable='driver', name='arm_driver_node',
             parameters=[config, {
                 'ruedas': ParameterValue(LaunchConfiguration('ruedas'), value_type=bool),
                 'estop_gpio_line': ParameterValue(LaunchConfiguration('seta_linea'),
                                                   value_type=int)}],
             output='screen', emulate_tty=True),
    ])
