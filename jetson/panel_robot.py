#!/usr/bin/env python3
"""Panel de MILO: botones para todo lo de robot.sh (mapear, guardar, navegar, ubicar, teleop...).

Abrir:  ./robot.sh panel   (o el ícono "Panel MILO" del escritorio)

Cada botón llama a ./robot.sh, así que hace exactamente lo mismo que la terminal.
  - Mapear / Navegar / Driver quedan corriendo aparte (logs en logs/<nombre>.txt) y siguen
    aunque se cierre el panel. Si ya hay algo corriendo, pregunta y lo detiene antes.
  - Guardar mapa, Ubicar, Vidrios, Liberar, Puertos, Recompilar: la salida sale abajo.
  - Teleop abre su propia terminal (necesita el teclado).
Arriba: modo actual, seta, batería y pose de AMCL (por ROS). La última pose de AMCL de cada
navegación se guarda en logs/ultima_pose.json para "Navegar desde la última pose".
"""
import glob
import json
import math
import os
import queue
import re
import subprocess
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

RAIZ = os.path.dirname(os.path.realpath(__file__))
ROBOT = os.path.join(RAIZ, 'robot.sh')
MAPAS = os.path.join(RAIZ, 'mapas')
LOGS = os.path.join(RAIZ, 'logs')
POSE_JSON = os.path.join(LOGS, 'ultima_pose.json')

LAUNCH = r'^\S*python3 /opt/ros/humble/bin/ros2 launch milo_mapeo '
PROCESOS = {  # modo -> patrón de pgrep -f
    'Mapeo': LAUNCH + 'mapeo.launch.py',
    'Navegación': LAUNCH + 'navegacion.launch.py',
    'Driver solo': r'^\S*python3 /opt/ros/humble/bin/ros2 run hoverboard_bridge bridge',
}
P_RVIZ = r'^/opt/ros/humble/lib/rviz2/rviz2'
P_TELEOP = r'^\S*python3 /opt/ros/humble/lib/teleop_twist_keyboard'
# Líneas de los logs largos que vale la pena mostrar en el panel
IMPORTANTE = re.compile(r'\[milo\]|ERROR|died|PARADA|Seta|health status|Managed nodes are active'
                        r'|Setting pose|Goal (succeeded|failed)|Sin feedback')


def pgrep(patron):
    r = subprocess.run(['pgrep', '-af', patron], capture_output=True, text=True)
    return [ln for ln in r.stdout.splitlines() if ln.strip()]


def mapas():
    return sorted((os.path.basename(p)[:-5] for p in glob.glob(os.path.join(MAPAS, '*.yaml'))
                   if not p.endswith('_keepout.yaml')),
                  key=lambda n: -os.path.getmtime(os.path.join(MAPAS, n + '.yaml')))


def entorno(**extra):
    env = dict(os.environ)
    env.setdefault('DISPLAY', ':0')
    env.update({k: str(v) for k, v in extra.items()})
    return env


class Ros:
    """Lee el estado del robot por ROS en un hilo aparte. Si rclpy no está, el panel sigue igual."""

    def __init__(self):
        self.parada = self.seta = self.volt = self.pct = self.pose = None
        self.t = {}
        self.error = None
        try:
            import rclpy  # noqa: F401
        except Exception as e:  # sin entorno ROS
            self.error = str(e)
            return
        threading.Thread(target=self.correr, daemon=True).start()

    def fresco(self, clave, seg=5.0):
        return time.time() - self.t.get(clave, 0) < seg

    def correr(self):
        import rclpy
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import Bool, Float32
        rclpy.init()
        n = rclpy.create_node('panel_robot')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def guardar(clave, attr, f=lambda m: m.data):
            def cb(m):
                setattr(self, attr, f(m))
                self.t[clave] = time.time()
            return cb

        def yaw(m):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            return (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))

        n.create_subscription(Bool, '/base/emergency_stop', guardar('parada', 'parada'), latched)
        n.create_subscription(Bool, '/base/emergency_stop/seta', guardar('seta', 'seta'), 10)
        n.create_subscription(Float32, '/hoverboard/bateria', guardar('volt', 'volt'), 10)
        n.create_subscription(Float32, '/hoverboard/bateria_pct', guardar('pct', 'pct'), 10)
        n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', guardar('pose', 'pose', yaw), 10)
        try:
            rclpy.spin(n)
        except Exception:
            pass


class Panel:
    def __init__(self, root):
        self.root = root
        self.ros = Ros()
        self.salida = queue.Queue()
        self.ocupado = None          # comando corto en curso
        self.tail_id = 0             # para cortar el seguimiento del log anterior
        self.modo = None
        self.mapa_nav = None
        self.t_pose_guardada = 0
        os.makedirs(LOGS, exist_ok=True)

        root.title('Panel MILO')
        root.minsize(620, 560)
        st = ttk.Style()
        st.configure('Grande.TButton', font=('TkDefaultFont', 11, 'bold'), padding=6)
        st.configure('Estado.TLabel', font=('TkDefaultFont', 11))

        # --- Estado ---
        fe = ttk.LabelFrame(root, text='Estado', padding=6)
        fe.pack(fill='x', padx=8, pady=(8, 4))
        self.l_modo = ttk.Label(fe, style='Estado.TLabel')
        self.l_seta = tk.Label(fe, font=('TkDefaultFont', 11, 'bold'), padx=8)
        self.l_bat = ttk.Label(fe, style='Estado.TLabel')
        self.l_pose = ttk.Label(fe, style='Estado.TLabel')
        self.l_modo.grid(row=0, column=0, sticky='w')
        self.l_seta.grid(row=0, column=1, sticky='e', padx=8)
        self.l_bat.grid(row=0, column=2, sticky='e')
        self.l_pose.grid(row=1, column=0, columnspan=3, sticky='w', pady=(4, 0))
        fe.columnconfigure(0, weight=1)

        cuerpo = ttk.Frame(root)
        cuerpo.pack(fill='x', padx=8)
        cuerpo.columnconfigure(0, weight=1)
        cuerpo.columnconfigure(1, weight=1)

        # --- Mapeo ---
        fm = ttk.LabelFrame(cuerpo, text='Mapeo', padding=6)
        fm.grid(row=0, column=0, sticky='nsew', padx=(0, 4), pady=4)
        self.v_rviz_map = tk.BooleanVar(value=True)
        ttk.Button(fm, text='Mapear (mapa nuevo)', style='Grande.TButton',
                   command=self.mapear).pack(fill='x')
        ttk.Checkbutton(fm, text='con RViz', variable=self.v_rviz_map).pack(anchor='w', pady=2)
        ttk.Label(fm, text='Nombre del mapa:').pack(anchor='w', pady=(6, 0))
        self.v_nombre = tk.StringVar(value=time.strftime('milo_%Y%m%d_%H%M'))
        ttk.Entry(fm, textvariable=self.v_nombre).pack(fill='x')
        ttk.Button(fm, text='Guardar mapa', command=self.guardar).pack(fill='x', pady=(4, 0))

        # --- Navegación ---
        fn = ttk.LabelFrame(cuerpo, text='Navegación', padding=6)
        fn.grid(row=0, column=1, sticky='nsew', padx=(4, 0), pady=4)
        ttk.Label(fn, text='Mapa:').pack(anchor='w')
        self.v_mapa = tk.StringVar()
        self.c_mapa = ttk.Combobox(fn, textvariable=self.v_mapa, state='readonly',
                                   postcommand=self.refrescar_mapas)
        self.c_mapa.pack(fill='x')
        self.refrescar_mapas()
        self.v_pose = tk.StringVar(value='ultima')
        ttk.Radiobutton(fn, text='desde la última pose de AMCL', value='ultima',
                        variable=self.v_pose).pack(anchor='w')
        ttk.Radiobutton(fn, text='desde el origen (0, 0)', value='origen',
                        variable=self.v_pose).pack(anchor='w')
        ttk.Button(fn, text='Navegar', style='Grande.TButton',
                   command=self.navegar).pack(fill='x', pady=(4, 0))
        fu = ttk.Frame(fn)
        fu.pack(fill='x', pady=(4, 0))
        ttk.Button(fu, text='Ubicar en el mapa', command=lambda: self.ubicar(False)).pack(
            side='left', fill='x', expand=True)
        ttk.Button(fu, text='Solo ver', command=lambda: self.ubicar(True)).pack(side='left', padx=(4, 0))
        ttk.Button(fn, text='Regenerar zonas de vidrio', command=self.vidrios).pack(fill='x', pady=(4, 0))

        # --- Control ---
        fc = ttk.LabelFrame(cuerpo, text='Control', padding=6)
        fc.grid(row=1, column=0, sticky='nsew', padx=(0, 4), pady=4)
        ttk.Button(fc, text='Teleop (teclado)', command=self.teleop).pack(fill='x')
        ttk.Button(fc, text='Liberar seta', command=lambda: self.corto('Liberar seta', ['liberar'])).pack(
            fill='x', pady=(4, 0))
        ttk.Button(fc, text='Abrir RViz', command=self.rviz).pack(fill='x', pady=(4, 0))
        ttk.Button(fc, text='Solo driver (sin lidar)', command=self.driver).pack(fill='x', pady=(4, 0))

        # --- Sistema ---
        fs = ttk.LabelFrame(cuerpo, text='Sistema', padding=6)
        fs.grid(row=1, column=1, sticky='nsew', padx=(4, 0), pady=4)
        tk.Button(fs, text='DETENER TODO', bg='#c62828', fg='white', activebackground='#8e0000',
                  activeforeground='white', font=('TkDefaultFont', 12, 'bold'),
                  command=self.detener).pack(fill='x')
        ttk.Button(fs, text='Ver log completo', command=self.ver_log).pack(fill='x', pady=(4, 0))
        fs2 = ttk.Frame(fs)
        fs2.pack(fill='x', pady=(4, 0))
        ttk.Button(fs2, text='Puertos USB', command=lambda: self.corto('Puertos', ['puertos'])).pack(
            side='left', fill='x', expand=True)
        ttk.Button(fs2, text='Recompilar', command=self.recompilar).pack(
            side='left', fill='x', expand=True, padx=(4, 0))

        # --- Salida ---
        fo = ttk.LabelFrame(root, text='Mensajes', padding=4)
        fo.pack(fill='both', expand=True, padx=8, pady=(4, 8))
        self.txt = tk.Text(fo, height=12, wrap='word', font=('Monospace', 9), state='disabled')
        sb = ttk.Scrollbar(fo, command=self.txt.yview)
        self.txt.configure(yscrollcommand=sb.set)
        self.txt.pack(side='left', fill='both', expand=True)
        sb.pack(side='right', fill='y')

        if self.ros.error:
            self.log(f'[panel] Sin ROS ({self.ros.error}): no se verá seta/batería/AMCL')
        self.ultimo_log = None
        self.actualizar()
        self.vaciar_salida()

    # ---------- utilidades ----------
    def log(self, texto):
        self.salida.put(texto.rstrip('\n'))

    def vaciar_salida(self):
        lineas = []
        while not self.salida.empty():
            lineas.append(self.salida.get())
        if lineas:
            self.txt.configure(state='normal')
            self.txt.insert('end', '\n'.join(lineas) + '\n')
            if int(self.txt.index('end-1c').split('.')[0]) > 2000:
                self.txt.delete('1.0', '500.0')
            self.txt.see('end')
            self.txt.configure(state='disabled')
        self.root.after(200, self.vaciar_salida)

    def refrescar_mapas(self):
        ms = mapas()
        self.c_mapa['values'] = ms
        if ms and self.v_mapa.get() not in ms:
            self.v_mapa.set(ms[0])

    def corriendo(self):
        return [m for m, p in PROCESOS.items() if pgrep(p)]

    # ---------- estado (cada 1 s) ----------
    def actualizar(self):
        modos = self.corriendo()
        self.modo = modos[0] if modos else None
        if self.modo == 'Navegación':
            m = re.search(r'mapa:=(\S+)\.yaml', ' '.join(pgrep(PROCESOS['Navegación'])))
            self.mapa_nav = os.path.basename(m.group(1)) if m else self.mapa_nav
        extra = [x for x, p in (('RViz', P_RVIZ), ('teleop', P_TELEOP)) if pgrep(p)]
        txt = ' + '.join(modos) if modos else 'Detenido'
        if self.modo == 'Navegación' and self.mapa_nav:
            txt += f' ({self.mapa_nav})'
        if extra:
            txt += '   ·   ' + ', '.join(extra)
        self.l_modo.configure(text='Modo: ' + txt)

        r = self.ros
        if r.fresco('parada', 3600) and r.parada is not None and (modos or r.fresco('seta')):
            if r.parada:
                suelta = r.fresco('seta') and r.seta is False
                self.l_seta.configure(text='SETA: falta LIBERAR' if suelta else 'SETA PRESIONADA',
                                      bg='#ef6c00' if suelta else '#c62828', fg='white')
            else:
                self.l_seta.configure(text='Listo para moverse', bg='#2e7d32', fg='white')
        else:
            self.l_seta.configure(text='Seta: sin driver', bg='#9e9e9e', fg='white')
        if r.fresco('volt', 90) and r.volt is not None:
            pct = f' ({r.pct:.0f} %)' if r.pct is not None else ''
            self.l_bat.configure(text=f'Batería {r.volt:.2f} V{pct}')
        else:
            self.l_bat.configure(text='Batería: —')
        if self.modo == 'Navegación' and r.fresco('pose', 3600) and r.pose:
            x, y, yaw = r.pose
            self.l_pose.configure(text=f'AMCL: x={x:.2f}  y={y:.2f}  giro={math.degrees(yaw):.0f}°')
            if self.mapa_nav and r.t['pose'] > self.t_pose_guardada:
                self.t_pose_guardada = r.t['pose']
                try:
                    with open(POSE_JSON, 'w') as f:
                        json.dump({'mapa': self.mapa_nav, 'x': x, 'y': y, 'yaw': yaw,
                                   'hora': time.strftime('%Y-%m-%d %H:%M:%S')}, f)
                except OSError:
                    pass
        else:
            self.l_pose.configure(text='AMCL: —')
        self.root.after(1000, self.actualizar)

    # ---------- comandos largos (quedan corriendo) ----------
    def lanzar(self, nombre, args, **env):
        modos = self.corriendo()
        if modos and not messagebox.askyesno(
                'Panel MILO', f'Ya está corriendo: {", ".join(modos)}.\n\n¿Detenerlo y lanzar {nombre}?'):
            return
        if self.ocupado:
            messagebox.showinfo('Panel MILO', f'Espera a que termine: {self.ocupado}')
            return

        def trabajo():
            if modos:
                self.log(f'[panel] Deteniendo {", ".join(modos)} ...')
                self.ejecutar(['detener'])
            ruta = os.path.join(LOGS, nombre.lower().replace(' ', '_') + '.txt')
            f = open(ruta, 'w')
            subprocess.Popen([ROBOT] + args, cwd=RAIZ, stdout=f, stderr=subprocess.STDOUT,
                             stdin=subprocess.DEVNULL, start_new_session=True, env=entorno(**env))
            f.close()
            self.ultimo_log = ruta
            self.log(f'[panel] {nombre} lanzado  (log: {ruta})')
            self.seguir_log(ruta)
        self.en_hilo(nombre, trabajo)

    def seguir_log(self, ruta):
        self.tail_id += 1
        mio = self.tail_id

        def tail():
            with open(ruta, errors='replace') as f:
                while mio == self.tail_id:
                    ln = f.readline()
                    if not ln:
                        time.sleep(0.3)
                        continue
                    if IMPORTANTE.search(ln):
                        self.log(re.sub(r'\x1b\[[0-9;]*m', '', ln).rstrip()[:200])
        threading.Thread(target=tail, daemon=True).start()

    def mapear(self):
        self.lanzar('Mapeo', [], RVIZ='true' if self.v_rviz_map.get() else 'false')

    def navegar(self):
        mapa = self.v_mapa.get()
        if not mapa:
            messagebox.showerror('Panel MILO', 'No hay mapas guardados: mapea y guarda primero.')
            return
        env = {}
        if self.v_pose.get() == 'ultima':
            try:
                with open(POSE_JSON) as f:
                    p = json.load(f)
            except (OSError, ValueError):
                p = None
            if p and p.get('mapa') == mapa:
                env = {'X': f"{p['x']:.3f}", 'Y': f"{p['y']:.3f}", 'YAW': f"{p['yaw']:.4f}"}
                self.log(f"[panel] Pose inicial = última de AMCL en {mapa} ({p['hora']}): "
                         f"x={p['x']:.2f} y={p['y']:.2f} giro={math.degrees(p['yaw']):.0f}°")
            elif not messagebox.askyesno(
                    'Panel MILO', f'No hay pose guardada de AMCL para "{mapa}".\n\n'
                                  '¿Navegar desde el origen (0, 0)? Después usa "Ubicar en el mapa".'):
                return
        self.lanzar('Navegación', ['navegar', mapa], **env)

    def driver(self):
        self.lanzar('Driver', ['driver'])

    def rviz(self):
        if pgrep(P_RVIZ):
            messagebox.showinfo('Panel MILO', 'RViz ya está abierto.')
            return
        f = open(os.path.join(LOGS, 'rviz.txt'), 'w')
        subprocess.Popen([ROBOT, 'rviz'], cwd=RAIZ, stdout=f, stderr=subprocess.STDOUT,
                         stdin=subprocess.DEVNULL, start_new_session=True, env=entorno())
        f.close()
        self.log('[panel] RViz abierto')

    def teleop(self):
        if pgrep(P_TELEOP):
            messagebox.showinfo('Panel MILO', 'Teleop ya está abierto: busca la ventana "MILO teleop".')
            return
        if not self.modo:
            messagebox.showwarning('Panel MILO', 'No hay driver corriendo: el robot no se va a mover.\n'
                                                 'Lanza Mapear, Navegar o Solo driver primero.')
        subprocess.Popen(['gnome-terminal', '--title=MILO teleop', '--', 'bash', '-c',
                          f'cd "{RAIZ}" && ./robot.sh teleop; echo; read -p "Enter para cerrar"'],
                         env=entorno(), start_new_session=True)
        self.log('[panel] Teleop abierto: haz clic en la ventana "MILO teleop" para manejar')

    def ver_log(self):
        if not self.ultimo_log:
            ls = sorted(glob.glob(os.path.join(LOGS, '*.txt')), key=os.path.getmtime)
            self.ultimo_log = ls[-1] if ls else None
        if not self.ultimo_log:
            messagebox.showinfo('Panel MILO', 'Todavía no hay logs.')
            return
        subprocess.Popen(['gnome-terminal', f'--title=Log {os.path.basename(self.ultimo_log)}', '--',
                          'tail', '-n', '300', '-f', self.ultimo_log], env=entorno(),
                         start_new_session=True)

    # ---------- comandos cortos (salida en el panel) ----------
    def en_hilo(self, nombre, fn):
        if self.ocupado:
            messagebox.showinfo('Panel MILO', f'Espera a que termine: {self.ocupado}')
            return
        self.ocupado = nombre

        def envuelto():
            try:
                fn()
            finally:
                self.ocupado = None
        threading.Thread(target=envuelto, daemon=True).start()

    def ejecutar(self, args):
        p = subprocess.Popen([ROBOT] + args, cwd=RAIZ, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             stdin=subprocess.DEVNULL, text=True, errors='replace', env=entorno())
        for ln in p.stdout:
            if ln.strip():
                self.log(ln[:200])
        return p.wait()

    def corto(self, nombre, args):
        def trabajo():
            self.log(f'[panel] {nombre} ...')
            rc = self.ejecutar(args)
            self.log(f'[panel] {nombre}: ' + ('listo' if rc == 0 else f'falló (código {rc})'))
        self.en_hilo(nombre, trabajo)

    def guardar(self):
        if self.modo != 'Mapeo':
            messagebox.showerror('Panel MILO', 'No hay mapeo corriendo: no hay mapa que guardar.')
            return
        n = re.sub(r'[^\w.-]', '_', self.v_nombre.get().strip()) or time.strftime('milo_%Y%m%d_%H%M')
        if os.path.exists(os.path.join(MAPAS, n + '.yaml')) and not messagebox.askyesno(
                'Panel MILO', f'Ya existe el mapa "{n}". ¿Sobrescribirlo?'):
            return
        self.corto(f'Guardar mapa {n}', ['mapa', n])
        self.v_nombre.set(time.strftime('milo_%Y%m%d_%H%M'))

    def ubicar(self, solo_ver):
        if self.modo != 'Navegación':
            messagebox.showerror('Panel MILO', 'Ubicar funciona con la navegación corriendo.')
            return
        mapa = self.mapa_nav or self.v_mapa.get()
        if not solo_ver and not messagebox.askokcancel(
                'Panel MILO', 'Deja el robot QUIETO mientras busca (1-3 min).\n'
                              'Si se mueve, la pose que se le pasa a AMCL queda vieja.'):
            return
        self.corto('Ubicar' + (' (solo ver)' if solo_ver else ''),
                   ['ubicar', mapa] + (['--solo-ver'] if solo_ver else []))

    def vidrios(self):
        mapa = self.v_mapa.get()
        if mapa:
            self.corto(f'Zonas de vidrio de {mapa}', ['vidrios', mapa])

    def recompilar(self):
        if self.corriendo() and not messagebox.askyesno(
                'Panel MILO', 'Hay cosas corriendo. ¿Recompilar igual?'):
            return
        self.corto('Recompilar', ['build'])

    def detener(self):
        self.tail_id += 1
        self.corto('Detener todo', ['detener'])


def main():
    root = tk.Tk()
    Panel(root)
    root.mainloop()


if __name__ == '__main__':
    main()
