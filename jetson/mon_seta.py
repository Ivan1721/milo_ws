#!/usr/bin/env python3
"""Monitor de diagnóstico: pin de la seta (pin 7 = AUD_MCLK) vs audio y AnyDesk.

Registra en ~/milo_ws/mon_seta.log, con hora local:
  - cada pulso del pin a 0 (inicio, duración, nº de lecturas)
  - cada cambio de estado de los PCM de audio (/proc/asound/card*/pcm*/sub*/status)
  - cada cambio en el nº de sesiones de AnyDesk y procesos de audio abiertos
Lee el pin a ~50 Hz (gpioget lo toma un instante; el driver puede leerlo a la vez).
Parar: kill <pid> (el pid queda en la primera línea del log).
"""
import glob
import os
import subprocess
import time
from datetime import datetime

LOG = os.path.expanduser('~/milo_ws/mon_seta.log')


def ahora():
    return datetime.now().strftime('%H:%M:%S.%f')[:-3]


def log(f, msg):
    f.write(f'{ahora()}  {msg}\n')
    f.flush()


def estado_audio():
    est = {}
    for p in glob.glob('/proc/asound/card*/pcm*/sub*/status'):
        try:
            txt = open(p).read()
        except OSError:
            continue
        linea = txt.splitlines()[0] if txt else ''
        if linea.startswith('state:'):
            linea = linea.split(':', 1)[1].strip()
        est[p.replace('/proc/asound/', '').replace('/status', '')] = linea or 'closed'
    return est


def anydesk():
    """Último 'Session count: N' del trace de AnyDesk (el proceso backend sigue vivo sin sesión)."""
    try:
        out = subprocess.run(['grep', 'Session count', os.path.expanduser('~/.anydesk/anydesk.trace')],
                             capture_output=True, text=True).stdout.strip().splitlines()
    except OSError:
        return '?'
    if not out:
        return '?'
    n = out[-1].split('Session count:')[1].split()[0]
    return 'sin sesión' if n == '0' else f'{n} sesión(es)'


def main():
    with open(LOG, 'a') as f:
        log(f, f'=== monitor iniciado (pid {os.getpid()}) ===')
        audio = estado_audio()
        ad = anydesk()
        log(f, f'AnyDesk: {ad}')
        abiertos = {k: v for k, v in audio.items() if v != 'closed'}
        log(f, f'audio abierto al iniciar: {abiertos or "ninguno"}')
        cero_ini, ceros, ult = None, 0, 0.0
        n = busy = 0
        t_resumen = time.monotonic()
        while True:
            r = subprocess.run(['gpioget', 'gpiochip0', '144'], capture_output=True, text=True)
            v = r.stdout.strip()
            t = time.monotonic()
            if v == '0':
                if cero_ini is None:
                    cero_ini, ceros = t, 0
                    log(f, 'PIN -> 0')
                ceros += 1
            elif v == '1':
                if cero_ini is not None:
                    log(f, f'PIN -> 1  (estuvo en 0 {(t - cero_ini) * 1000:.0f} ms, {ceros} lecturas)')
                    cero_ini = None
            else:
                busy += 1
            n += 1
            # audio y AnyDesk cada ~0.2 s
            if t - ult > 0.2:
                ult = t
                nuevo = estado_audio()
                for k, val in nuevo.items():
                    if audio.get(k) != val:
                        log(f, f'audio {k}: {audio.get(k, "?")} -> {val}')
                audio = nuevo
                a = anydesk()
                if a != ad:
                    log(f, f'AnyDesk: {ad} -> {a}')
                    ad = a
            if t - t_resumen > 300:
                log(f, f'(vivo: {n} lecturas en 5 min, {busy} ocupadas)')
                n = busy = 0
                t_resumen = t
            time.sleep(0.02)


if __name__ == '__main__':
    main()
