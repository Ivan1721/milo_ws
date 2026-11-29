from glob import glob

from setuptools import setup

package_name = 'milo_mapeo'

setup(
    name=package_name,
    version='0.1.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.xml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        # Ventana "seta soltada -> LIBERAR" (ros2 run milo_mapeo aviso_parada)
        ('lib/' + package_name, ['scripts/aviso_parada', 'scripts/calibrar_giro', 'scripts/camara',
                                     'scripts/zonas_vidrio',
                                     'scripts/ubicar', 'scripts/limitar_teleop']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
)
