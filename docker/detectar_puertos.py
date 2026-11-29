#!/usr/bin/env python3
"""Averigua cuál puerto serie es el hoverboard y cuál el RPLIDAR C1 (corre en el PC, sin ROS).

Por qué hace falta: las ruedas y el lidar usan dos adaptadores CP2102 IDÉNTICOS (mismo número de
serie, "0001"), así que /dev/serial/by-id no los distingue y /dev/ttyUSB0 / ttyUSB1 se intercambian
según el orden en que se enchufan. En la Jetson se resuelve con una regla udev por puerto físico
del hub (/dev/milo_ruedas, /dev/milo_lidar); en el PC, este script los reconoce por cómo hablan:

  - HOVERBOARD: su placa manda telemetría sola a 115200 baudios, tramas que empiezan con 0xABCD.
    Solo se ESCUCHA 1.2 s; no se le manda nada. (Si la placa está apagada no transmite: no se
    encuentra. Se apaga sola a los minutos sin comandos.)
  - RPLIDAR: se le pide su identificación (GET_INFO, bytes A5 50) a 460800 baudios y contesta
    con A5 5A... No se arranca el motor.
  - El Arduino del brazo (CH340 "USB2.0-Serial") se salta: no se abre, para no reiniciarlo.

Imprime dos líneas para usar con eval en bash, con la ruta por puerto físico cuando existe:
    HOVER=/dev/serial/by-path/...   LIDAR=/dev/serial/by-path/...
y deja vacía la que no encuentre. Uso:  eval "$(python3 docker/detectar_puertos.py)"

Con --informe (lo que corre "./robot.sh sensores") muestra una tabla con TODO lo que Milo necesita
enchufado (ruedas, lidar, Arduino del brazo, cámara de la pinza, webcam, control de Xbox) y con
--guardar <archivo> deja los puertos en un archivo que robot.sh lee solo la próxima vez.
"""
import glob
import os
import select
import subprocess
import sys
import termios
import time


def propiedad(dev, clave):
    """Un dato de udev del dispositivo (por ejemplo ID_MODEL)."""
    r = subprocess.run(['udevadm', 'info', '-q', 'property', '-n', dev],
                       capture_output=True, text=True)
    for linea in r.stdout.splitlines():
        if linea.startswith(clave + '='):
            return linea.split('=', 1)[1]
    return ''


def abrir(dev, baudios):
    """Abre el puerto en crudo, sin HUPCL (al cerrarlo no baja DTR)."""
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = a[1] = a[3] = 0
    a[2] = (a[2] | termios.CS8 | termios.CREAD | termios.CLOCAL) & ~termios.HUPCL
    a[4] = a[5] = baudios
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIFLUSH)
    return fd


def leer(fd, segundos):
    datos = b''
    fin = time.time() + segundos
    while time.time() < fin:
        if select.select([fd], [], [], 0.1)[0]:
            datos += os.read(fd, 1024)
    return datos


def ruta_fija(dev):
    """El enlace de /dev/serial/by-path que apunta a dev (no cambia al reenchufar), o dev."""
    for enlace in glob.glob('/dev/serial/by-path/*'):
        if os.path.realpath(enlace) == os.path.realpath(dev):
            return enlace
    return dev


def buscar():
    """(hover, lidar): la ruta de cada uno ('' si no aparece). Abre y escucha cada puerto."""
    hover = lidar = ''
    for dev in sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')):
        if propiedad(dev, 'ID_MODEL') == 'USB2.0-Serial':
            continue  # Arduino del brazo
        try:
            fd = abrir(dev, termios.B115200)
            datos = leer(fd, 1.2)
            os.close(fd)
            if datos.count(b'\xcd\xab') > 5:
                hover = hover or ruta_fija(dev)
                continue
            # Hasta 3 intentos: si el lidar quedó escaneando o el puerto se quedó trabado después
            # de un corte del USB, la primera apertura no contesta y la siguiente sí. Antes de
            # preguntar se le manda STOP (A5 25) y se descarta lo que estuviera mandando.
            for _ in range(3):
                fd = abrir(dev, termios.B460800)
                os.write(fd, b'\xa5\x25')
                time.sleep(0.15)
                termios.tcflush(fd, termios.TCIFLUSH)
                os.write(fd, b'\xa5\x50')
                datos = leer(fd, 0.6)
                os.close(fd)
                if b'\xa5\x5a' in datos[:8]:
                    lidar = lidar or ruta_fija(dev)
                    break
                time.sleep(0.3)
        except OSError as e:
            print(f'[milo] No pude abrir {dev}: {e}', file=sys.stderr)
    return hover, lidar


def arduino_brazo():
    """El Arduino del brazo (CH340 con producto "USB2.0-Serial"), SIN abrirlo: abrir el puerto
    lo reinicia y pierde la cuenta de pasos."""
    for dev in sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')):
        if propiedad(dev, 'ID_MODEL') == 'USB2.0-Serial':
            return ruta_fija(dev)
    return ''


def usb(vid_pid):
    """/dev/bus/usb/BBB/DDD del primer dispositivo USB con ese vendedor:producto, o ''."""
    r = subprocess.run(['lsusb', '-d', vid_pid], capture_output=True, text=True)
    partes = r.stdout.split()
    if len(partes) < 4:
        return ''
    return f'/dev/bus/usb/{partes[1]}/{partes[3].rstrip(":")}'


def informe(guardar):
    """Tabla de TODO lo que Milo necesita enchufado a este PC, y (con --guardar) el archivo de
    puertos que robot.sh lee solo. Es lo que corre "./robot.sh sensores"."""
    hover, lidar = buscar()
    arduino = arduino_brazo()
    gemini = usb('2bc5:0614')
    webcams = [w for w in sorted(glob.glob('/dev/v4l/by-id/*-video-index0'))
               if 'orbbec' not in w.lower()]
    control = sorted(glob.glob('/dev/input/js*'))
    filas = [
        ('Ruedas (hoverboard)', hover,
         'no aparece: ¿la placa está ENCENDIDA? (se apaga sola a los minutos sin uso)'),
        ('Lidar (RPLIDAR C1)', lidar,
         'no aparece: enchúfalo DIRECTO al PC (un hub sin fuente se cae al girar el motor)'),
        ('Arduino del brazo', arduino, 'no aparece: revisa el cable USB del Arduino Mega'),
        ('Cámara de la pinza (Gemini)',
         gemini if not gemini or os.access(gemini, os.W_OK) else gemini + '  (SIN PERMISO)',
         'no aparece: revisa su cable USB'),
        ('Webcam', webcams[0] if webcams else '', 'no hay (opcional)'),
        ('Control de Xbox', control[0] if control else '',
         'no aparece: conéctalo por USB o Bluetooth (opcional)'),
    ]
    print()
    print('  Qué                             Dónde está')
    print('  ------------------------------  ----------------------------------------')
    for nombre, donde, falta in filas:
        print(f'  {"OK " if donde else "-- "}{nombre:<29}{donde or falta}')
    if gemini and not os.access(gemini, os.W_OK):
        print('\n  La cámara necesita la regla udev: ver docker/udev/README.md')
    puertos = [(c, v) for c, v in (('HOVER', hover), ('LIDAR', lidar), ('ARDUINO', arduino))
               if v]
    if guardar and puertos:
        with open(guardar, 'w') as f:
            f.write('# Puertos de Milo en ESTE PC. Lo escribe "./robot.sh sensores" y lo lee\n'
                    '# robot.sh al empezar. Correrlo de nuevo si se cambian los cables.\n')
            for clave, valor in puertos:
                f.write(f'{clave}={valor}\n')
        print(f'\n  Guardado en {guardar}: ./robot.sh ya usa estos puertos.')
    elif guardar:
        print('\n  No encontré ningún puerto: no guardo nada.')
    print()


def main():
    if '--informe' in sys.argv:
        guardar = (sys.argv[sys.argv.index('--guardar') + 1]
                   if '--guardar' in sys.argv else '')
        informe(guardar)
        return
    hover, lidar = buscar()
    print(f'HOVER={hover}')
    print(f'LIDAR={lidar}')


if __name__ == '__main__':
    main()
