"""cobot_bridge: la NUC calcula la cinematica y manda los movimientos al S32K312 por UART.

Usa la traduccion de Cobot_4GDL_CLIK_Gemelo.m (cinematica del CAD, muneca paralela al piso,
limites y revision de choques con piso, base y hombro).

Seguridad (por defecto NO mueve el brazo):
  - enviar_movimientos = False  -> solo calcula e imprime los comandos (simulacion).
  - Sin "tomar_cero" no se mueve nada (cero = brazo en REPOSO, apoyado en sus topes).
  - Antes de mover se calcula y revisa TODA la secuencia; si un paso choca o no llega,
    no se mueve nada.
  - Cada comando "multi" se revisa otra vez (camino en linea recta de angulos).
  - /tlaloc/estop = True -> manda '!' y PARO al S32K312 (detiene y SOSTIENE posicion).
  - Watchdog del firmware: la NUC manda un byte cada 200 ms; si se cae, el brazo se detiene.

Servicios (std_srvs/Trigger):
  /cobot/tomar_cero      el brazo DEBE estar en reposo
  /cobot/ir_a_trabajo    -> trabajo (tubo 2 horizontal), desde reposo, lista o donde se quedo
  /cobot/ir_a_lista      trabajo -> pose lista
  /cobot/secuencia_demo  tomar y entregar pieza (la secuencia del .m), desde reposo o trabajo
  /cobot/ir_a_reposo     trabajo -> reposo
  /cobot/regresar        desde donde este: sube, va a lista, a trabajo y a reposo (revisado)
  /cobot/detener         '!': detiene y sostiene
  /cobot/rearmar         libera el paro del S32K312 (solo si /tlaloc/estop no esta activo)

Topicos:  /cobot/joint_states (medido)   /cobot/q_plan (lo que calcula la NUC)
"""
import math
import os
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from tlaloc_cobot.cinematica import (Parametros, poses, secuencia_demo, ejecutar, p_art, p_tarea,
                                     puntos_de_paso, revisar_recta, tarea_cobot)
from tlaloc_cobot.protocolo import trama, parsear_telemetria

try:
    import serial
except ImportError:          # se avisa al arrancar si hace falta
    serial = None

NOMBRES = ["cobot_q1", "cobot_q2", "cobot_q3", "cobot_q4"]
SIN_REVISAR_REPOSO = math.radians(15)   # cerca del reposo el brazo toca sus topes (igual que el .m)
TOL_POSE = math.radians(2.0)


class CobotBridge(Node):
    def __init__(self):
        super().__init__("cobot_bridge")
        self.declare_parameter("puerto", "")                 # "" = sin tarjeta (simulacion)
        self.declare_parameter("baud", 115200)
        self.declare_parameter("enviar_movimientos", False)
        self.declare_parameter("perfil_vel_deg_s", 5.0)      # igual que "perfil 5 10" del .m
        self.declare_parameter("perfil_acel_deg_s2", 10.0)
        self.declare_parameter("wd_ms", 1000)
        self.declare_parameter("tele_hz", 10)
        # Medido el 17-nov: con "mover 5" el motor 1 gira a la DERECHA, y en la cinematica
        # q1 positivo es a la IZQUIERDA -> el motor 1 va al reves que q1.
        self.declare_parameter("signo_q1", -1.0)
        # Si un movimiento termina "INCOMPLETO" pero cada motor quedo a menos de esto del
        # objetivo, se acepta y se sigue (el siguiente comando se calcula desde lo medido).
        self.declare_parameter("tol_llegada_deg", 2.0)
        # Cero (reposo) escrito a mano, en grados de salida del firmware. Vacio = usar el archivo
        # guardado por tomar_cero (solo valido si los motores NO se apagaron desde entonces).
        self.declare_parameter("cero_deg", [0.0])

        self.par = Parametros()
        self.par.signo_real = np.array([float(self.get_parameter("signo_q1").value), 1.0, 1.0, 1.0])
        self.q_reposo, self.q_trabajo, self.q_lista = poses(self.par)
        self.enviar = bool(self.get_parameter("enviar_movimientos").value)
        self.vel = float(self.get_parameter("perfil_vel_deg_s").value)
        self.acel = float(self.get_parameter("perfil_acel_deg_s2").value)

        self.lock = threading.Lock()
        self.medidos = {}
        self.t_medido = 0.0
        self.offset_deg = None
        self.tol_llegada = float(self.get_parameter("tol_llegada_deg").value)
        self.archivo_cero = os.path.expanduser("~/.ros/tlaloc_cobot_cero.txt")
        self.q_plan = self.q_reposo.copy()
        self.paro = False
        self.estop_amr = False
        self.ocupado = False
        self.fin_mov = threading.Event()
        self.res_mov = ""
        self.ser = None

        self.pub_med = self.create_publisher(JointState, "/cobot/joint_states", 10)
        self.pub_plan = self.create_publisher(JointState, "/cobot/q_plan", 10)
        self.create_subscription(Bool, "/tlaloc/estop", self.cb_estop, 10)
        for nombre, cb in (("tomar_cero", self.srv_cero), ("ir_a_trabajo", self.srv_trabajo),
                           ("ir_a_lista", self.srv_lista), ("secuencia_demo", self.srv_demo),
                           ("ir_a_reposo", self.srv_reposo), ("detener", self.srv_detener),
                           ("rearmar", self.srv_rearmar), ("regresar", self.srv_regresar)):
            self.create_service(Trigger, "/cobot/" + nombre, cb)
        self.create_timer(0.2, self.publicar_plan)

        puerto = str(self.get_parameter("puerto").value)
        if puerto:
            if serial is None:
                raise RuntimeError("Falta pyserial: sudo apt install python3-serial")
            self.ser = serial.Serial(puerto, int(self.get_parameter("baud").value), timeout=0.1)
            threading.Thread(target=self.leer_serie, daemon=True).start()
            time.sleep(0.3)
            for c in ("eco 0", "tele %d" % int(self.get_parameter("tele_hz").value),
                      "wd %d" % int(self.get_parameter("wd_ms").value),
                      "perfil %.0f %.0f" % (self.vel, self.acel)):
                self.escribir(trama(c))
                time.sleep(0.1)
            threading.Thread(target=self.hilo_latido, daemon=True).start()
            self.get_logger().info("Conectado a %s" % puerto)
            self.cargar_cero()
        else:
            self.get_logger().warn("SIN TARJETA (puerto vacio): todo es simulacion")

        modo = "REAL: SE MUEVE EL BRAZO" if self.enviar else "SIMULACION: no se mandan movimientos"
        self.get_logger().warn("cobot_bridge en modo %s" % modo)
        self.get_logger().warn("Brazo en REPOSO -> llamar /cobot/tomar_cero antes de mover")

    # ------------------------------------------------------------- UART
    def escribir(self, datos: bytes):
        if self.ser is not None:
            with self.lock:
                self.ser.write(datos)

    def hilo_latido(self):
        """Un byte cada 0.2 s en su propio hilo (asi no se atrasa mientras se calcula un plan)."""
        while rclpy.ok():
            try:
                self.escribir(b"\r")
            except Exception:        # noqa: BLE001
                pass
            time.sleep(0.2)

    def cargar_cero(self):
        manual = list(self.get_parameter("cero_deg").value)
        if len(manual) == 4:
            self.offset_deg = np.array(manual, dtype=float)
            self.get_logger().warn("Cero escrito a mano: %s" % manual)
        elif os.path.isfile(self.archivo_cero):
            try:
                self.offset_deg = np.array([float(v) for v in open(self.archivo_cero).read().split()])
                self.get_logger().warn(
                    "Cero cargado de %s: %s. Valido SOLO si los motores no se apagaron desde que se tomo."
                    % (self.archivo_cero, np.round(self.offset_deg, 3).tolist()))
            except (OSError, ValueError):
                self.offset_deg = None
        if self.offset_deg is None:
            self.get_logger().warn("Sin cero: brazo en REPOSO -> llamar /cobot/tomar_cero")

    def leer_serie(self):
        buf = b""
        while rclpy.ok():
            try:
                buf += self.ser.read(256)
            except Exception as e:      # noqa: BLE001
                self.get_logger().error("UART: %s" % e)
                time.sleep(1.0)
                continue
            while b"\n" in buf:
                linea, buf = buf.split(b"\n", 1)
                self.procesar(linea.decode("ascii", "ignore").strip())

    def procesar(self, linea):
        if not linea:
            return
        tele = parsear_telemetria(linea)
        if tele is not None:
            self.medidos.update(tele)
            self.t_medido = time.monotonic()
            self.publicar_medido()
            return
        if "[MOVE] OK" in linea:
            self.res_mov = "OK"; self.fin_mov.set()
        elif "[MOVE] PARO" in linea or "[MOVE] INCOMPLETO" in linea:
            self.res_mov = linea; self.fin_mov.set()
        elif any(t in linea for t in ("No se mueve", "Bloqueado", "PARO activo", "Ocupado",
                                      "$ERR", "Uso:", "Desplazamiento cero", "No hay motores")):
            self.res_mov = linea; self.fin_mov.set()
        if "[PARO]" in linea or "[WD]" in linea:
            self.paro = "[PARO]" in linea or self.paro
        if "PARO activo" in linea:
            self.paro = True
        if any(s in linea for s in ("[PARO]", "[WD]", "ERR", "ALERTA", "No se mueve",
                                    "INCOMPLETO", "Bloqueado", "PARO activo", "Ocupado")):
            self.get_logger().warn("S32K312: %s" % linea)
        elif "[MOVE]" in linea or "[AUTO]" in linea or "Watchdog" in linea:
            self.get_logger().info("S32K312: %s" % linea)

    # ---------------------------------------------------------- estado
    def q_medido(self):
        """q [rad] medido, o None si no hay datos frescos de los 4 motores."""
        if self.offset_deg is None or time.monotonic() - self.t_medido > 0.6:
            return None
        ids = self.par.id_nodo
        if not all(i in self.medidos for i in ids):
            return None
        pos = np.array([self.medidos[i]["pos_deg"] for i in ids])
        return np.radians(self.par.signo_real * (pos - self.offset_deg))

    def publicar_medido(self):
        ids = self.par.id_nodo
        if self.offset_deg is None or not all(i in self.medidos for i in ids):
            return
        q = self.q_medido()
        if q is None:
            return
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = NOMBRES
        m.position = q.tolist()
        self.pub_med.publish(m)

    def publicar_plan(self):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = NOMBRES
        m.position = self.q_plan.tolist()
        self.pub_plan.publish(m)

    def q_actual(self):
        if self.enviar:
            return self.q_medido()
        return self.q_plan.copy()

    # --------------------------------------------------------- paro
    def cb_estop(self, msg):
        if msg.data and not self.estop_amr:
            self.get_logger().error("PARO del AMR: deteniendo y sosteniendo el brazo")
            self.escribir(b"!")
            self.escribir(trama("paro"))
            self.paro = True
            self.res_mov = "PARO"; self.fin_mov.set()
        self.estop_amr = bool(msg.data)

    # ------------------------------------------------------- movimiento
    def cerca(self, q, q_ref):
        return q is not None and float(np.max(np.abs(q - q_ref))) <= TOL_POSE

    def mover_a(self, q_obj):
        """Un comando multi hasta q_obj (ya revisado). '' si OK, o el motivo del fallo."""
        if self.paro:
            return "paro activo (rearmar)"
        q_desde = self.q_actual()
        if q_desde is None:
            return "sin telemetria fresca de los 4 motores o sin cero tomado"
        delta = self.par.signo_real * np.degrees(np.asarray(q_obj) - q_desde)
        if np.max(np.abs(delta)) > 178.0:
            return "un motor tendria que girar %.1f deg en un comando" % float(np.max(np.abs(delta)))
        partes = ["%d %.2f" % (i, d) for i, d in zip(self.par.id_nodo, delta) if abs(d) >= 0.05]
        if not partes:
            self.q_plan = np.asarray(q_obj).copy()
            return ""
        cmd = "multi " + " ".join(partes)
        dmax = float(np.max(np.abs(delta)))
        t_mov = dmax / self.vel + self.vel / self.acel
        if not self.enviar:
            self.get_logger().info("[SIM] mandaria: %s  (~%.1f s)" % (cmd, t_mov))
            time.sleep(0.3)
            self.q_plan = np.asarray(q_obj).copy()
            return ""
        self.get_logger().info("Enviando: %s  (~%.1f s)" % (cmd, t_mov))
        self.fin_mov.clear()
        self.res_mov = ""
        self.escribir(trama(cmd))
        if not self.fin_mov.wait(t_mov + 6.0):
            self.escribir(b"!")
            return "sin respuesta del S32K312 (se mando '!')"
        if self.res_mov != "OK":
            time.sleep(0.3)                      # telemetria fresca despues de congelar
            q_med = self.q_actual()
            if q_med is None:
                return self.res_mov or "fallo"
            err = self.par.signo_real * np.degrees(q_med - np.asarray(q_obj))
            self.get_logger().warn("Error al terminar [deg]: q1 %.2f  q2 %.2f  q3 %.2f  q4 %.2f"
                                   % tuple(err))
            if "INCOMPLETO" in self.res_mov and float(np.max(np.abs(err))) <= self.tol_llegada:
                self.get_logger().warn("Llego dentro de %.1f deg: se acepta y se sigue" % self.tol_llegada)
            else:
                return self.res_mov or "fallo"
        self.q_plan = np.asarray(q_obj).copy()
        return ""

    def ejecutar_pasos(self, pasos):
        """1) calcula y revisa TODO (igual que ejecutar() del .m), 2) lo convierte a comandos
        multi revisados, 3) los manda uno por uno."""
        q0 = self.q_actual()
        if q0 is None:
            return "sin telemetria fresca o sin cero tomado"
        sec = ejecutar(self.par, q0, pasos)
        if not sec["completa"]:
            r = sec["resumen"][-1]
            return "el paso '%s' termina en %s: no se movio nada" % (r["nombre"], r["estado"])
        plan = []
        for r in sec["resumen"]:
            if r["tipo"] == "pinza":
                plan.append(("pinza", r["nombre"], r["pinza"]))
                continue
            q_prev = r["tray"][0]
            for qp in puntos_de_paso(r["tray"], self.par):
                m = revisar_recta(q_prev, qp, self.par, r["sin_revisar"], r["tray"][0])
                if m:
                    return "el paso '%s' choca (%s): no se movio nada" % (r["nombre"], m)
                plan.append(("mover", r["nombre"], qp))
                q_prev = qp
        n_mov = sum(1 for p in plan if p[0] == "mover")
        self.get_logger().info("Plan revisado: %d pasos, %d comandos multi" % (len(sec["resumen"]), n_mov))
        anterior = ""
        for tipo, nombre, obj in plan:
            if nombre != anterior:
                self.get_logger().info("Paso: %s" % nombre)
                anterior = nombre
            if tipo == "pinza":
                self.get_logger().warn("PINZA %s: el firmware aun no tiene comando de pinza"
                                       % ("CERRAR" if obj else "ABRIR"))
                time.sleep(self.par.t_pinza)
                continue
            r = self.mover_a(obj)
            if r:
                return "%s: %s" % (nombre, r)
        return ""

    def ir_a_trabajo(self):
        """Desde reposo, desde la pose lista o desde donde se haya quedado (siempre revisado)."""
        q = self.q_actual()
        if q is None:
            return "sin telemetria fresca o sin cero tomado"
        return self.ejecutar_pasos([p_art("Ir a trabajo", self.q_trabajo,
                                          SIN_REVISAR_REPOSO if self.cerca(q, self.q_reposo) else 0.0)])

    def ir_a_lista(self):
        if not self.cerca(self.q_actual(), self.q_trabajo):
            return "primero /cobot/ir_a_trabajo"
        return self.ejecutar_pasos([p_art("Ir a pose lista", self.q_lista, 0.0)])

    def demo(self):
        q = self.q_actual()
        pasos = secuencia_demo(self.par)
        if self.cerca(q, self.q_reposo):
            pass
        elif self.cerca(q, self.q_trabajo):
            pasos = pasos[1:]
        else:
            return "la secuencia empieza en reposo o en trabajo"
        return self.ejecutar_pasos(pasos)

    def ir_a_reposo(self):
        q = self.q_actual()
        if not self.cerca(q, self.q_trabajo):
            return "primero ir a la pose de trabajo"
        # Los ultimos 15 deg antes del reposo no se revisan: ahi el brazo toca sus topes.
        m = revisar_recta(q, self.q_reposo, self.par, SIN_REVISAR_REPOSO, self.q_reposo)
        if m:
            return "camino inseguro: " + m
        return self.mover_a(self.q_reposo)

    def regresar(self):
        """Desde donde este: subir 10 cm (si esta abajo) -> lista -> trabajo -> reposo. Todo revisado."""
        q = self.q_actual()
        if q is None:
            return "sin telemetria fresca o sin cero tomado"
        if self.cerca(q, self.q_reposo):
            return ""
        pasos = []
        if not (self.cerca(q, self.q_trabajo) or self.cerca(q, self.q_lista)):
            x = tarea_cobot(q, self.par)
            pasos.append(p_tarea("Subir 10 cm", np.r_[x[:3] + np.array([0.0, 0.0, 0.10]), -math.pi / 2]))
            pasos.append(p_art("Regresar a lista", self.q_lista, 0.0, True))
        elif self.cerca(q, self.q_lista):
            pass
        if not self.cerca(q, self.q_trabajo):
            pasos.append(p_art("Regresar a trabajo", self.q_trabajo, 0.0))
        if pasos:
            r = self.ejecutar_pasos(pasos)
            if r:
                return r
        return self.ir_a_reposo()

    def lanzar(self, nombre, funcion, respuesta):
        if self.ocupado:
            respuesta.success = False
            respuesta.message = "ocupado con otro movimiento"
            return respuesta

        def trabajo():
            self.ocupado = True
            try:
                r = funcion()
                if r:
                    self.get_logger().error("%s FALLO: %s" % (nombre, r))
                else:
                    self.get_logger().info("%s TERMINADO" % nombre)
            finally:
                self.ocupado = False

        threading.Thread(target=trabajo, daemon=True).start()
        respuesta.success = True
        respuesta.message = "%s iniciado (ver la ventana del nodo)" % nombre
        return respuesta

    # ---------------------------------------------------------- servicios
    def srv_cero(self, _req, res):
        ids = self.par.id_nodo
        if self.ser is None:
            self.offset_deg = np.zeros(4)
            self.q_plan = self.q_reposo.copy()
            res.success, res.message = True, "simulacion: cero = reposo"
            return res
        if time.monotonic() - self.t_medido > 0.6 or not all(i in self.medidos for i in ids):
            res.success = False
            res.message = "faltan datos de algun motor (ids %s). Revisar telemetria" % (ids,)
            return res
        self.offset_deg = np.array([self.medidos[i]["pos_deg"] for i in ids])
        self.q_plan = self.q_reposo.copy()
        try:
            os.makedirs(os.path.dirname(self.archivo_cero), exist_ok=True)
            with open(self.archivo_cero, "w") as f:
                f.write(" ".join("%.4f" % v for v in self.offset_deg))
        except OSError as e:
            self.get_logger().error("No pude guardar el cero: %s" % e)
        res.success = True
        res.message = "cero tomado (el brazo debe estar en REPOSO): %s" % np.round(self.offset_deg, 2).tolist()
        return res

    def srv_trabajo(self, _req, res):
        return self.lanzar("Ir a trabajo", self.ir_a_trabajo, res)

    def srv_lista(self, _req, res):
        return self.lanzar("Ir a pose lista", self.ir_a_lista, res)

    def srv_demo(self, _req, res):
        return self.lanzar("Secuencia demo", self.demo, res)

    def srv_reposo(self, _req, res):
        return self.lanzar("Ir a reposo", self.ir_a_reposo, res)

    def srv_regresar(self, _req, res):
        return self.lanzar("Regresar a reposo", self.regresar, res)

    def srv_detener(self, _req, res):
        self.escribir(b"!")
        self.res_mov = "DETENIDO"
        self.fin_mov.set()
        res.success, res.message = True, "detenido: ejes sostenidos"
        return res

    def srv_rearmar(self, _req, res):
        if self.estop_amr:
            res.success, res.message = False, "el paro del AMR sigue presionado"
            return res
        self.escribir(trama("rearmar"))
        self.paro = False
        res.success, res.message = True, "rearmar enviado"
        return res


def main():
    rclpy.init()
    nodo = CobotBridge()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        if nodo.ser is not None:
            nodo.escribir(b"!")         # al cerrar: detener y sostener
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
