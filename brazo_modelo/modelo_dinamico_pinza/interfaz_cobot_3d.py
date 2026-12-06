"""
Interfaz del cobot (fase 1) con gemelo digital 3D.

- Dibuja el brazo con las piezas reales del CAD, gripper incluido (STEP -> cobot_mallas.npz)
  y lo mueve con la telemetria de los encoders.
- Manda los comandos con verificacion: $comando*HH (HH = XOR de lo que va entre $ y *).
- PARO enclavado (igual que SW2), REARMAR (igual que SW3), watchdog con latido.
- Boton "Ir a pose de trabajo": tubo 2 horizontal y tubo 3 paralelo (calculado del CAD).

Requisitos:  pip install pyserial matplotlib numpy
Uso:         python interfaz_cobot_3d.py          (placa en COM, 460800 baud)
             python interfaz_cobot_3d.py --sim    (simulador, sin hardware)
cobot_mallas.npz debe estar en la misma carpeta que este archivo.

El cero de cada motor es el REPOSO (homing contra topes): con el brazo en reposo,
presiona "Fijar reposo = 0". Sin eso, el 3D no se mueve y "Ir a pose de trabajo" no actua.
Esta interfaz NO sustituye un paro de emergencia fisico.
"""
import argparse
import math
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from tkinter.scrolledtext import ScrolledText

import numpy as np
import serial
import serial.tools.list_ports
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

BAUD = 460800
IDS = (1, 2, 3, 4)                         # ID CAN de q1..q4
POSE_TRABAJO = {2: -29.8, 3: -2.1}         # grados de motor desde el reposo
# Limites en grados de motor desde el reposo (q1, q4 PROVISIONALES). q2 > 0 = contra el piso,
# q3 > 0 = contra la pieza gris del hombro. La interfaz rechaza movimientos fuera de rango.
LIMITES = {1: (-90.0, 90.0), 2: (-180.0, 0.0), 3: (-315.0, 0.0), 4: (-175.0, 175.0)}
ESTADOS = {0: "UNDEF", 1: "IDLE (libre)", 2: "ARRANQUE", 3: "CALIB", 4: "CALIB",
           6: "CALIB", 7: "CALIB", 8: "BLOQUEADO", 13: "HOMING"}
COLORES = {"pieza": (0.86, 0.86, 0.86), "motor": (0.14, 0.14, 0.15),
           "tubo": (0.70, 0.76, 0.86), "conector": (0.10, 0.10, 0.11),
           "pinza": (0.95, 0.55, 0.15), "dedo": (0.30, 0.30, 0.32)}   # gripper


def trama(cmd):
    """'paro' -> '$paro*0C'"""
    x = 0
    for ch in cmd:
        x ^= ord(ch)
    return f"${cmd}*{x:02X}"


def parsear_telemetria(linea):
    i = linea.find("@E,")
    if i < 0:
        return None
    partes = linea[i + 3:].strip().split(";")
    try:
        ms = int(partes[0])
    except ValueError:
        return None
    motores = {}
    for p in partes[1:]:
        c = p.split(",")
        if len(c) != 8:
            continue
        try:
            motores[int(c[0])] = {"pos": int(c[1]) / 1000.0, "vel": int(c[2]) / 1000.0,
                                  "estado": int(c[3]), "error": int(c[4], 16),
                                  "sostenido": c[5] == "1", "edad": int(c[6])}
        except ValueError:
            continue
    return ms, motores


# --------------------------------------------------------------------------
# Gemelo 3D: piezas del CAD + cadena de articulaciones exportada de SolidWorks
# --------------------------------------------------------------------------
class Gemelo3D:
    CUERPOS = ("base", "L1", "L2", "L3", "L4")

    def __init__(self, archivo):
        d = np.load(archivo)
        self.F0 = d["F0"]                        # mundo (Y arriba) -> marco 0 (Z arriba)
        self.q_mod_reposo = d["q_mod_reposo"]    # coordenadas del modelo en el reposo
        self.z_piso = float(d["y_piso"])
        self.T0 = {c: d["T_" + c] for c in self.CUERPOS}
        self.B = {n: d[n + "_B"] for n in ("q1", "q2", "q3", "q4")}
        self.F = {n: d[n + "_F"] for n in ("q1", "q2", "q3", "q4")}
        self.tris, self.base_color, self.cuerpo_de = [], [], []
        for k in sorted(d.files):
            if not k.endswith("_v"):
                continue
            cuerpo = k.split("_")[0]
            v, f = d[k].astype(float), d[k[:-2] + "_f"]
            self.tris.append(v[f])
            self.base_color.append(np.tile(COLORES[str(d[k[:-2] + "_c"])], (len(f), 1)))
            self.cuerpo_de.append(np.full(len(f), self.CUERPOS.index(cuerpo)))
        self.tris = np.vstack(self.tris)                     # (N,3,3) en el marco del cuerpo
        self.base_color = np.vstack(self.base_color)
        self.cuerpo_de = np.concatenate(self.cuerpo_de)
        self.luz = np.array([0.35, -0.55, 0.76]) / np.linalg.norm([0.35, -0.55, 0.76])

    @staticmethod
    def _rz(grados):
        c, s = math.cos(math.radians(grados)), math.sin(math.radians(grados))
        T = np.eye(4)
        T[:2, :2] = [[c, -s], [s, c]]
        return T

    def transformadas(self, q_motor):
        """q_motor: grados de motor desde el reposo (q1..q4) -> pose de cada cuerpo."""
        qs = self.q_mod_reposo - np.asarray(q_motor, float)
        inv = np.linalg.inv
        T = {"base": self.T0["base"]}
        T["L1"] = T["base"] @ self.F["q1"] @ inv(self._rz(qs[0])) @ inv(self.B["q1"])
        T["L2"] = T["L1"] @ self.B["q2"] @ self._rz(qs[1]) @ inv(self.F["q2"])
        T["L3"] = T["L2"] @ self.B["q3"] @ self._rz(qs[2]) @ inv(self.F["q3"])
        T["L4"] = T["L3"] @ self.B["q4"] @ self._rz(qs[3]) @ inv(self.F["q4"])
        return T

    def triangulos(self, q_motor):
        T = self.transformadas(q_motor)
        out = np.empty_like(self.tris)
        for i, c in enumerate(self.CUERPOS):
            m = self.cuerpo_de == i
            M = self.F0 @ T[c][:3, :3]
            t = self.F0 @ T[c][:3, 3]
            out[m] = self.tris[m] @ M.T + t
        n = np.cross(out[:, 1] - out[:, 0], out[:, 2] - out[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        luz = 0.35 + 0.65 * np.abs(n @ self.luz)
        return out, np.clip(self.base_color * luz[:, None], 0, 1)


# --------------------------------------------------------------------------
# Simulador del firmware de la fase 1 (mismo protocolo), solo para probar
# --------------------------------------------------------------------------
class FirmwareSimulado:
    def __init__(self):
        self.q = queue.Queue()
        self.t0 = time.monotonic()
        self.tele_hz, self.vmax, self.amax = 0, 20.0, 40.0
        self.paro, self.wd_ms, self.wd_disp = False, 0, False
        self.ultimo_rx = time.monotonic()
        self.buf = ""
        self.lock = threading.Lock()
        offset = {1: 3.2, 2: -1.5, 3: 7.7, 4: 0.4}   # el encoder no arranca en 0
        self.m = {i: dict(pos=offset[i], vel=0.0, obj=None, v=0.0, a=0.0, estado=8) for i in IDS}
        self.vivo = True
        threading.Thread(target=self._bucle, daemon=True).start()
        self._out("=== SIMULADOR FASE 1 (auto-bloqueo activo) ===")

    def _out(self, s):
        self.q.put(s)

    def write(self, data):
        with self.lock:
            for ch in data.decode(errors="ignore"):
                self.ultimo_rx = time.monotonic()
                if ch in "!\x1b":
                    self._congelar("PARAR enviado: ejes sostenidos.")
                elif ch in "\r\n":
                    linea, self.buf = self.buf.strip(), ""
                    if not linea:
                        continue
                    if self.wd_disp:
                        self.wd_disp = False
                        self._out("[WD] Comunicacion restablecida.")
                    if linea.startswith("$"):
                        if "*" not in linea or trama(linea[1:linea.rfind("*")]) != linea:
                            self._out("$ERR,CHECKSUM")
                            continue
                        linea = linea[1:linea.rfind("*")]
                    self._comando(linea.lower().split())
                else:
                    self.buf += ch

    def close(self):
        self.vivo = False

    def _congelar(self, msg):
        for m in self.m.values():
            m["obj"], m["vel"] = None, 0.0
        self._out(msg)

    def _comando(self, a):
        c = a[0]
        if c == "tele" and len(a) == 2:
            self.tele_hz = max(0, min(20, int(float(a[1]))))
            self._out(f"Telemetria a {self.tele_hz} Hz.")
        elif c == "eco":
            self._out("Eco apagado." if a[-1] == "0" else "Eco activado.")
        elif c == "perfil" and len(a) == 3:
            self.vmax, self.amax = float(a[1]), float(a[2])
            self._out(f"Perfil: {self.vmax:.0f} g/s, {self.amax:.0f} g/s2 (salida).")
        elif c == "parar":
            self._congelar("PARAR enviado: ejes sostenidos.")
        elif c == "paro":
            self.paro = True
            self._congelar("[PARO] Activado por comando: ejes sostenidos.")
        elif c == "rearmar":
            if not self.paro:
                self._out("No hay paro activo.")
            else:
                self.paro = False
                self._out("[REARME] Paro liberado: se aceptan movimientos.")
        elif c == "wd" and len(a) == 2:
            self.wd_ms = int(float(a[1]))
            self.wd_ms = 0 if self.wd_ms == 0 else max(100, self.wd_ms)
            self._out("Watchdog apagado." if self.wd_ms == 0 else
                      f"Watchdog: detiene y sostiene si no llega nada en {self.wd_ms} ms.")
        elif c == "seg":
            self._out(f"PARO={'ACTIVO' if self.paro else 'no'} WD={self.wd_ms} ms")
        elif c in ("multi", "mover"):
            if self.paro:
                self._out("PARO activo: rearmar con SW3 o REARMAR antes de mover.")
                return
            if c == "multi":
                orden = [(int(a[k]), float(a[k + 1])) for k in range(1, len(a) - 1, 2)]
            else:
                orden = [(i, float(a[2])) for i in IDS] if a[1] == "todos" else []
            if not orden:
                self._out("Comando/argumentos invalidos.")
                return
            dmax = max(abs(d) for _, d in orden)
            for i, d in orden:
                k = abs(d) / dmax
                self.m[i].update(obj=self.m[i]["pos"] + d, v=self.vmax * k, a=self.amax * k)
            self._out(f"[MOVE] {len(orden)} motor(es) en marcha. '!' detiene y sostiene.")
        elif c in ("buscar", "sostener"):
            self._out("Todos los motores sostenidos.")
        else:
            self._out("Comando/argumentos invalidos. Usar ayuda.")

    def _bucle(self):
        dt, ultimo = 0.01, 0.0
        while self.vivo:
            time.sleep(dt)
            ahora = time.monotonic()
            with self.lock:
                if self.wd_ms and not self.wd_disp and (ahora - self.ultimo_rx) * 1000 > self.wd_ms:
                    self.wd_disp = True
                    self._congelar("[WD] Sin mensajes: movimiento detenido, ejes sostenidos.")
                for m in self.m.values():
                    if m["obj"] is None:
                        continue
                    e = m["obj"] - m["pos"]
                    s = 1.0 if e > 0 else -1.0
                    if abs(e) <= m["vel"] ** 2 / (2 * m["a"]) + 1e-3:
                        m["vel"] -= s * m["a"] * dt
                    else:
                        m["vel"] = max(-m["v"], min(m["v"], m["vel"] + s * m["a"] * dt))
                    m["pos"] += m["vel"] * dt
                    if abs(e) < 0.05 and abs(m["vel"]) < 1.0:
                        m.update(pos=m["obj"], vel=0.0, obj=None)
                        if all(x["obj"] is None for x in self.m.values()):
                            self._out("[MOVE] OK: objetivos alcanzados; motores permanecen habilitados.")
                if self.tele_hz and ahora - ultimo >= 1.0 / self.tele_hz:
                    ultimo = ahora
                    seg = [f"{i},{int(m['pos'] * 1000)},{int(m['vel'] * 1000)},{m['estado']},0,1,5,4800"
                           for i, m in self.m.items()]
                    self._out("@E," + str(int((ahora - self.t0) * 1000)) + "".join(";" + s for s in seg))


class EnlaceSerie:
    def __init__(self, puerto):
        self.ser = serial.Serial(puerto, BAUD, timeout=0.05)
        self.q = queue.Queue()
        self.lock = threading.Lock()
        self.vivo = True
        threading.Thread(target=self._leer, daemon=True).start()

    def _leer(self):
        buf = b""
        while self.vivo:
            try:
                buf += self.ser.read(512)
            except serial.SerialException as e:
                self.q.put(f"[GUI] Error de puerto: {e}")
                break
            while b"\n" in buf:
                linea, buf = buf.split(b"\n", 1)
                self.q.put(linea.decode(errors="replace").strip("\r"))

    def write(self, data):
        with self.lock:
            self.ser.write(data)
            self.ser.flush()

    def close(self):
        self.vivo = False
        try:
            self.ser.close()
        except serial.SerialException:
            pass


# --------------------------------------------------------------------------
# Interfaz
# --------------------------------------------------------------------------
class App:
    def __init__(self, raiz, simulado=False):
        self.r = raiz
        self.r.title("Cobot - gemelo digital y control (fase 1)")
        self.enlace = None
        self.simulado = tk.BooleanVar(value=simulado)
        self.ultimo = {}
        self.cero = None                 # posicion de cada motor en el reposo
        self.t_tele = 0.0
        self.t_dibujo = 0.0
        self.estado_seg = "—"
        ruta = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cobot_mallas.npz")
        self.gemelo = Gemelo3D(ruta)
        self._construir()
        self._dibujar([0, 0, 0, 0])
        self.r.bind("<Escape>", lambda e: self.paro())
        self.r.protocol("WM_DELETE_WINDOW", self.cerrar)
        self.r.after(50, self._ciclo)
        self.r.after(200, self._latido)

    # ---------- construccion ----------
    def _construir(self):
        sup = ttk.Frame(self.r, padding=6)
        sup.pack(fill="x")
        ttk.Label(sup, text="Puerto:").pack(side="left")
        self.puerto = ttk.Combobox(sup, width=10, values=[p.device for p in serial.tools.list_ports.comports()])
        self.puerto.pack(side="left")
        if self.puerto["values"]:
            self.puerto.current(0)
        ttk.Checkbutton(sup, text="Simulador", variable=self.simulado).pack(side="left", padx=6)
        self.b_con = ttk.Button(sup, text="Conectar", command=self.conectar)
        self.b_con.pack(side="left")
        self.lbl_estado = ttk.Label(sup, text="Desconectado", foreground="gray")
        self.lbl_estado.pack(side="right")
        self.lbl_seg = ttk.Label(sup, text="", font=("Segoe UI", 10, "bold"))
        self.lbl_seg.pack(side="right", padx=12)

        cuerpo = ttk.Frame(self.r, padding=6)
        cuerpo.pack(fill="both", expand=True)
        izq = ttk.Frame(cuerpo)
        izq.pack(side="left", fill="y")
        centro = ttk.Frame(cuerpo)
        centro.pack(side="left", fill="both", expand=True, padx=6)

        self.b_paro = tk.Button(izq, text="PARO\n(ESC)", bg="#c62828", fg="white", font=("Segoe UI", 16, "bold"),
                                height=2, command=self.paro)
        self.b_paro.pack(fill="x")
        ttk.Button(izq, text="Rearmar (SW3)", command=lambda: self.enviar("rearmar")).pack(fill="x", pady=(4, 2))
        self.wd = tk.BooleanVar(value=False)
        ttk.Checkbutton(izq, text="Watchdog 500 ms (con latido)", variable=self.wd,
                        command=lambda: self.enviar("wd 500" if self.wd.get() else "wd 0")).pack(anchor="w")

        hom = ttk.LabelFrame(izq, text="Reposo y poses", padding=6)
        hom.pack(fill="x", pady=6)
        ttk.Button(hom, text="Fijar reposo = 0 (brazo en reposo)", command=self.fijar_cero).pack(fill="x")
        ttk.Button(hom, text="Ir a pose de trabajo", command=self.ir_trabajo).pack(fill="x", pady=2)
        ttk.Label(hom, text="Tubo 2 horizontal, tubo 3 paralelo\n(q2 = -29.8°, q3 = -2.1°)", foreground="gray").pack()

        mov = ttk.LabelFrame(izq, text="Mover a la vez (grados, relativo)", padding=6)
        mov.pack(fill="x", pady=6)
        self.filas = []
        for k in range(4):
            on, deg = tk.BooleanVar(value=False), tk.StringVar(value="-5" if k in (1, 2) else "5")
            f = ttk.Frame(mov)
            f.pack(fill="x")
            ttk.Checkbutton(f, text=f"q{k + 1}", variable=on).pack(side="left")
            ttk.Entry(f, width=8, textvariable=deg).pack(side="left", padx=4)
            self.filas.append((IDS[k], on, deg))
        ttk.Button(mov, text="Mover seleccionados", command=self.mover).pack(fill="x", pady=(4, 0))
        p = ttk.Frame(mov)
        p.pack(fill="x", pady=(4, 0))
        self.vmax, self.amax = tk.StringVar(value="5"), tk.StringVar(value="10")
        ttk.Label(p, text="v").pack(side="left")
        ttk.Entry(p, width=4, textvariable=self.vmax).pack(side="left")
        ttk.Label(p, text="a").pack(side="left")
        ttk.Entry(p, width=4, textvariable=self.amax).pack(side="left")
        ttk.Button(p, text="Perfil", command=lambda: self.enviar(f"perfil {self.vmax.get()} {self.amax.get()}")).pack(side="left", padx=4)

        cmd = ttk.LabelFrame(izq, text="Comando (se envia con $...*HH)", padding=6)
        cmd.pack(fill="x", pady=6)
        self.cmd = ttk.Entry(cmd)
        self.cmd.pack(fill="x")
        self.cmd.bind("<Return>", lambda e: (self.enviar(self.cmd.get()), self.cmd.delete(0, "end")))

        cols = ("q", "ang", "vel", "estado", "err")
        self.tabla = ttk.Treeview(izq, columns=cols, show="headings", height=4)
        for c, t, w in zip(cols, ("Motor", "Ángulo [°]", "Vel [°/s]", "Estado", "Error"), (50, 75, 65, 90, 60)):
            self.tabla.heading(c, text=t)
            self.tabla.column(c, width=w, anchor="center")
        self.tabla.pack(fill="x", pady=4)

        self.fig = Figure(figsize=(7, 6), dpi=100)
        self.ax = self.fig.add_subplot(111, projection="3d")
        self.fig.subplots_adjust(0, 0, 1, 1)
        self.ax.set_xlim(-0.4, 0.7); self.ax.set_ylim(-0.55, 0.55); self.ax.set_zlim(-0.1, 1.0)
        try:
            self.ax.set_box_aspect((1, 1, 1), zoom=1.25)
        except TypeError:                         # matplotlib < 3.6
            self.ax.set_box_aspect((1, 1, 1))
        self.ax.view_init(elev=18, azim=-62)
        self.ax.set_xlabel("x [m]"); self.ax.set_ylabel("y [m]"); self.ax.set_zlabel("z [m]")
        zp = self.gemelo.z_piso
        piso = [[(-0.4, -0.55, zp), (0.7, -0.55, zp), (0.7, 0.55, zp), (-0.4, 0.55, zp)]]
        self.ax.add_collection3d(Poly3DCollection(piso, facecolor=(0.6, 0.65, 0.7, 0.25), edgecolor="none"))
        self.malla = Poly3DCollection(np.zeros((1, 3, 3)), edgecolor="none")
        self.ax.add_collection3d(self.malla)
        self.lienzo = FigureCanvasTkAgg(self.fig, master=centro)
        self.lienzo.get_tk_widget().pack(fill="both", expand=True)
        self.lbl_cero = ttk.Label(centro, text="Reposo SIN FIJAR: con el brazo en reposo, presiona 'Fijar reposo = 0'.",
                                  foreground="#ef6c00")
        self.lbl_cero.pack(anchor="w")

        self.log = ScrolledText(self.r, height=7, font=("Consolas", 9), state="disabled")
        self.log.pack(fill="x", padx=6, pady=(0, 6))

    # ---------- conexion ----------
    def conectar(self):
        if self.enlace:
            self.enlace.close()
            self.enlace = None
            self.b_con.config(text="Conectar")
            return
        try:
            self.enlace = FirmwareSimulado() if self.simulado.get() else EnlaceSerie(self.puerto.get())
        except serial.SerialException as e:
            messagebox.showerror("Puerto", f"No se pudo abrir {self.puerto.get()}:\n{e}")
            return
        self.b_con.config(text="Desconectar")
        self.cero = None
        self._log("[GUI] Conectado a %s baud." % BAUD)
        self.enlace.write(b"\r")
        self.enviar("eco 0", silencioso=True)
        self.enviar("tele 10", silencioso=True)

    def enviar(self, texto, silencioso=False):
        texto = texto.strip()
        if not self.enlace or not texto:
            return
        if not silencioso:
            self._log("> " + texto)
        self.enlace.write((trama(texto) + "\r").encode())

    def _latido(self):
        if self.enlace and self.wd.get():
            self.enlace.write(b"\r")              # cualquier byte alimenta el watchdog
        self.r.after(200, self._latido)

    # ---------- acciones ----------
    def paro(self):
        if self.enlace:
            self.enlace.write(b"!")               # detiene en la interrupcion, sin esperar
            self.enviar("paro")                   # y deja el paro ENCLAVADO
        self.b_paro.config(bg="#8e0000")
        self.r.after(200, lambda: self.b_paro.config(bg="#c62828"))

    def fijar_cero(self, confirmar=True):
        if not all(i in self.ultimo for i in IDS):
            messagebox.showwarning("Reposo", "Aun no llega telemetria de los 4 motores.")
            return
        if confirmar and not messagebox.askyesno("Fijar reposo",
                "¿El brazo esta EN REPOSO ahora?\n(eslabon 2 en el piso, eslabon 3 en su tope,\n"
                "muneca doblada sobre el eslabon 3, base al frente)\n\n"
                "Si no lo esta, los angulos y 'Ir a pose de trabajo' quedaran mal."):
            return
        self.cero = {i: self.ultimo[i]["pos"] for i in IDS}
        self.lbl_cero.config(text="Reposo fijado: angulos medidos desde el reposo.", foreground="#2e7d32")
        self._log("[GUI] Reposo = 0: " + ", ".join(f"q{k + 1}={self.cero[i]:.2f}" for k, i in enumerate(IDS)))

    def q_motor(self):
        if self.cero is None or not all(i in self.ultimo for i in IDS):
            return None
        return [self.ultimo[i]["pos"] - self.cero[i] for i in IDS]

    def ir_trabajo(self):
        q = self.q_motor()
        if q is None:
            messagebox.showwarning("Pose de trabajo", "Primero fija el reposo (brazo en reposo).")
            return
        partes = [f"{i} {POSE_TRABAJO[i] - q[i - 1]:.2f}" for i in (2, 3) if abs(POSE_TRABAJO[i] - q[i - 1]) > 0.05]
        if partes:
            self.enviar("multi " + " ".join(partes))

    def mover(self):
        q = self.q_motor()
        if q is None:
            messagebox.showwarning("Mover", "Primero fija el reposo (brazo en reposo).\n"
                                   "Sin el cero no se pueden revisar los limites.")
            return
        partes = []
        for i, on, deg in self.filas:
            if on.get():
                try:
                    d = float(deg.get())
                except ValueError:
                    messagebox.showerror("Mover", "Grados invalidos.")
                    return
                if d != 0:
                    lo, hi = LIMITES[i]
                    meta = q[i - 1] + d
                    if not lo - 0.05 <= meta <= hi + 0.05:
                        messagebox.showerror("Fuera de limite",
                            f"q{i}: {q[i - 1]:.1f} + ({d:g}) = {meta:.1f} grados, fuera de [{lo:g}, {hi:g}].\n"
                            + ("Positivo mete el eslabon 2 al piso." if i == 2 else
                               "Positivo empuja el eslabon 3 contra el hombro." if i == 3 else ""))
                        return
                    partes.append(f"{i} {d:g}")
        if partes:
            self.enviar("multi " + " ".join(partes))

    # ---------- datos ----------
    def _ciclo(self):
        if self.enlace:
            try:
                while True:
                    linea = self.enlace.q.get_nowait()
                    tel = parsear_telemetria(linea)
                    if tel:
                        self.ultimo = tel[1]
                        self.t_tele = time.monotonic()
                    elif linea.strip() and not linea.startswith("CAN["):
                        self._log(linea.strip())
                        if "[PARO]" in linea:
                            self.estado_seg = "PARO"
                        elif "[REARME]" in linea:
                            self.estado_seg = "OK"
                        elif "[WD] Sin" in linea:
                            self.estado_seg = "WATCHDOG"
                        elif "[WD] Comunicacion" in linea:
                            self.estado_seg = "OK"
            except queue.Empty:
                pass
            viejo = time.monotonic() - self.t_tele
            self.lbl_estado.config(text="Telemetria OK" if viejo < 1 else "SIN TELEMETRIA",
                                   foreground="#2e7d32" if viejo < 1 else "#c62828")
            color = {"PARO": "#c62828", "WATCHDOG": "#c62828", "OK": "#2e7d32"}.get(self.estado_seg, "gray")
            self.lbl_seg.config(text=f"Seguridad: {self.estado_seg}", foreground=color)
            self._tabla()
            q = self.q_motor()
            if q is not None and time.monotonic() - self.t_dibujo > 0.12:
                self._dibujar(q)
        self.r.after(50, self._ciclo)

    def _tabla(self):
        self.tabla.delete(*self.tabla.get_children())
        for k, i in enumerate(IDS):
            d = self.ultimo.get(i)
            if not d:
                continue
            ang = d["pos"] - self.cero[i] if self.cero else d["pos"]
            self.tabla.insert("", "end", values=(f"q{k + 1}", f"{ang:.1f}", f"{d['vel']:.1f}",
                                                 ESTADOS.get(d["estado"], d["estado"]),
                                                 f"{d['error']:X}" if d["error"] else "0"))

    def _dibujar(self, q):
        tris, colores = self.gemelo.triangulos(q)
        self.malla.set_verts(tris)
        self.malla.set_facecolor(colores)
        self.lienzo.draw_idle()
        self.t_dibujo = time.monotonic()

    def _log(self, texto):
        self.log.config(state="normal")
        self.log.insert("end", time.strftime("%H:%M:%S ") + texto + "\n")
        self.log.see("end")
        self.log.config(state="disabled")

    def cerrar(self):
        if self.enlace:
            try:
                self.enlace.write((trama("tele 0") + "\r").encode())
            except Exception:
                pass
            self.enlace.close()
        self.r.destroy()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="usar el simulador en lugar del puerto serie")
    a = ap.parse_args()
    raiz = tk.Tk()
    raiz.geometry("1250x820")
    App(raiz, simulado=a.sim)
    raiz.mainloop()
