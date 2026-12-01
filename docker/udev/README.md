# Puertos fijos de Milo (udev)

El RPLIDAR C1, el hoverboard y el Arduino Mega del brazo aparecen como `/dev/ttyUSBx` y el número
cambia según el orden en que se conectan. Con esta regla quedan siempre como `/dev/rplidar`,
`/dev/hoverboard` y `/dev/arduino_brazo` (la línea del Arduino ya viene completa: es un clon con
chip CH340 y se reconoce por el nombre `USB2.0-Serial`, porque el Mega de la hoverboard también es
CH340 pero dice `USB Serial`; ver el comentario en la regla).

**Ubuntu y el CH340:** el programa `brltty` (para pantallas braille) reclama los chips CH340 y el
puerto desaparece un segundo después de conectarlo (en `journalctl -k`: "interface 0 claimed by
ch341 while 'brltty' sets config"). Si no se usa una pantalla braille: `sudo apt remove brltty` y
volver a conectar el Arduino.

1. En el computador de Milo, con los dos conectados: `./robot.sh puertos`
   Muestra cada `/dev/ttyUSBx` con su `idVendor`, `idProduct` y `serial`.
2. Copia esos valores en `99-milo.rules` (reemplaza los `CAMBIAR_...`).
   Si el adaptador no tiene `serial`, borra esa condición de la línea.
3. Instala la regla:
   ```bash
   sudo cp docker/udev/99-milo.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ls -l /dev/rplidar /dev/hoverboard
   ```
Sin reglas no pasa nada: `./robot.sh sensores` reconoce cada puerto escuchándolo y lo guarda, y
los demás comandos lo usan solos (o a mano: `LIDAR=/dev/ttyUSB0 HOVER=/dev/ttyUSB1 ./robot.sh mapear`).

## Cámara Orbbec Gemini Plus

La regla `99-gemini.rules` da permiso de usar la cámara sin ser root. No hay que completar nada; se
instala una vez en cada PC donde se conecte la cámara:

```bash
sudo cp docker/udev/99-gemini.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Después se revisa que los dos dispositivos digan `crw-rw-rw-` (si no, desconectar y volver a conectar
la cámara):

```bash
lsusb -d 2bc5: | sed -E 's#Bus ([0-9]+) Device ([0-9]+).*#/dev/bus/usb/\1/\2#' | xargs ls -l
```
