"""rutina: ciclo completo de la celda con el AMR Tlaloc + cobot + camara (30-nov-2026).

Ciclo (servicio /rutina/ciclo):
  1. Nav2 a RECOGER -> AMCL se actualiza quieto -> ajuste_mesa contra la mesa (0.434 m)
  2. Fotos A y B con la camara -> correccion del agarre ("tara diferencial", abajo)
  3. Agarre con las poses ensenadas el 30-nov (+ correccion) -> levantar -> pose de transporte
  4. Retroceder 25 cm -> Nav2 a UR3 -> AMCL quieto -> ajuste_mesa (0.382 m)
  5. Dejar la pieza (secuencia ensenada) -> pose de transporte
  6. Retroceder 25 cm -> Nav2 a INICIO
Cada paso revisa su resultado. Si algo falla la rutina SE DETIENE y dice que paso.
Mientras el brazo se mueve, la base queda DESARMADA (no puede moverse).

Servicios (std_srvs/Trigger; cada uno espera a que termine y responde OK o la falla):
  /rutina/ciclo                 ciclo completo (empezando en INICIO)
  /rutina/detener               detiene todo: cancela Nav2, desarma la base y congela el brazo
  /rutina/ir_recoger            Nav2 a RECOGER + ajuste fino
  /rutina/recoger               (ya en RECOGER) fotos + agarre + transporte
  /rutina/ir_ur3                retroceder + Nav2 a UR3 + ajuste fino
  /rutina/dejar                 (ya en UR3) dejar la pieza
  /rutina/ir_inicio             retroceder + Nav2 a INICIO
  /rutina/fotos                 (ya en RECOGER) solo las fotos y la correccion; NO agarra
  /rutina/ajustar_recoger, /rutina/ajustar_ur3   solo el ajuste fino (ya frente a la mesa)
  /rutina/calibrar_fondos       (en RECOGER con la mesa VACIA) fondos A y B, se guardan en disco
  /rutina/calibrar_referencia   (en RECOGER con la pieza en su MARCA) foto de referencia

Topico /rutina/estado (String, JSON, 2 Hz): ocupado, paso, ultimo, ok, ciclos, correccion_mm.
Topico /rutina/evento (String): PIEZA_ENTREGADA en cuanto la pinza suelta la pieza en el UR3.

Camara, "tara diferencial":
  La triangulacion da la pieza en el marco de la camara RESPECTO A LOS FONDOS (alinea cada toma
  con su fondo). Con la referencia (pieza en su marca) y el agarre ensenado para esa referencia:
    d_cam = punto - punto_ref ;  d_cam.x += (du1 - du1_ref) * Z / fx
  (du1 = cuanto se movio la imagen contra el fondo = cuanto se estaciono distinto el AMR).
  d_cam se gira al marco del brazo con la inclinacion de la camara en la pose A (cam_pitch_deg)
  y se suma (solo x, y) al agarre ensenado. Si la correccion pasa de max_correccion_m, se detiene.
  Si la camara falla: usa el agarre ensenado (sin_camara_usa_aprendido) y lo avisa.
"""
import json
import math
import os
import re
import threading
import time
from datetime import datetime

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger

MOVIO = ('[MOVE] OK', 'ya esta ahi')
PINZA = ('[PINZA] posicion',)


class Falla(Exception):
    pass


class Detenida(Exception):
    pass


class FallaCamara(Falla):
    """Falla de la camara (no del brazo): se puede seguir con el agarre ensenado."""


def leer_zonas(ruta):
    ruta = os.path.expanduser(ruta)
    if not os.path.isfile(ruta):
        return {}
    with open(ruta, encoding='utf-8') as f:
        datos = yaml.safe_load(f) or {}
    zonas = {}
    for nombre, z in (datos.get('zonas') or {}).items():
        try:
            zonas[str(nombre).upper()] = (float(z['x']), float(z['y']),
                                          math.radians(float(z['yaw_deg'])))
        except (TypeError, KeyError, ValueError):
            continue
    return zonas


class Rutina(Node):
    def __init__(self):
        super().__init__('rutina')
        p = self.declare_parameter
        p('zonas_archivo', '~/mapas/zonas.yaml')
        p('calib_archivo', '~/mapas/rutina_calib.yaml')
        p('usar_camara', True)
        p('sin_camara_usa_aprendido', False)   # 1-dic: sin camara NO agarra a ciegas (se detiene)
        p('max_correccion_m', 0.37)         # 1-dic: cruz a 14/15 cm de los lados, 11.3/33.2 cm frente/atras (esquina mas lejana 36 cm)
        p('factor_corrimiento', 1.0)    # 3-dic: 0.65 salio de una medida mala (du -103); con du bueno da 1.0
        # 3-dic: centrar de lado (mecanum) con la foto A antes de medir la pieza
        # 3-dic: revisar con la camara que la pieza ya no este en la mesa; si sigue, reintentar
        p('verificar_agarre', True)
        p('intentos_recoger', 3)
        p('verificar_radio_px', 80.0)     # blob a menos de esto de donde estaba = sigue ahi
        p('paro_cancela', True)           # 3-dic: el paro del AMR cancela la rutina
        p('centrar_lateral', True)
        p('centrar_tol_px', 8.0)          # corrimiento aceptado contra la referencia (~3 mm)
        p("centrar_m_por_px", 0.00025)    # 3-dic: con odometria: 1.4 cm = 58 px, 0.6 cm = 26 px
        p('centrar_paso_max_m', 0.05)     # maximo por movimiento
        p('centrar_max_m', 0.12)          # maximo total: si hace falta mas, se detiene
        p('centrar_intentos', 3)
        p('centrar_v_max', 0.12)          # 3-dic: si no avanza, sube la velocidad hasta esto
        p("centrar_v", 0.06)              # m/s de lado (3-dic: a 0.03 los pasos chicos no vencen la friccion)
        p('centrar_min_cc', 0.7)          # score de la franja de mesa: si es menor no se mueve
        p('debug_camara', '~/triangulation_debug')
        p('escala_correccion', 1.0)         # factor sobre dx, dy (ajustar con la tabla real vs medido)
        p('rot_correccion_deg', 9.7)        # 2-dic: tabla real vs medido (6 puntos): la camara mide
                                            #   girado -9.7 grados respecto a los ejes del brazo
        p('max_correccion_z_m', 0.03)       # la mesa no cambia de altura: si sale mas, foto mala
        p('cam_pitch_deg', 29.3)            # 2-dic: medido con el tablero (eje optico vs mesa 29.3)
        # 2-dic: ganancias nuevas de los motores (PID): 20/40 probado OK con la secuencia de agarre
        p('perfil_rapido', [20.0, 40.0])    # sin pieza
        p('perfil_carga', [20.0, 40.0])     # con la pieza
        p('perfil_fino', [12.0, 25.0])      # cerca de la mesa (entrar, bajar, soltar)
        # 2-dic: firmware nuevo, VELMIN (ningun eje baja de 6 g/s; el corto llega antes). Cerca de la
        # mesa se usa 0 (todos llegan juntos): con ejes desfasados el TCP no va por el camino de
        # siempre y la mesa NO esta en el modelo de choques de la NXP.
        p('velmin_normal', 6.0)             # en el aire (transporte <-> poses de foto)
        p('velmin_mesa', 0.0)               # TODO agarrar() y dejar(): caminos ensenados junto a mesa/carton
        p('usar_gravedad', True)            # compensacion de gravedad de la NXP (gravedad on)
        p('carga_pieza_kg', 0.10)           # masa de la pieza: se avisa al cerrar la pinza
        p('fotos_sin_gravedad', True)       # fotos A/B sin gravedad (geometria medida asi)
        p('reintentos_nav', 2)
        p('timeout_nav_s', 180.0)
        p('timeout_brazo_s', 120.0)
        p('espera_foto_s', 0.5)              # minimo; luego esperar_quieto
        p('quieto_tol_deg', 0.10)           # 1-dic: el brazo oscila al estar estirado (sin
        p('quieto_ventana_s', 0.6)          #   compensacion de gravedad): se espera a que las
        p('quieto_max_s', 5.0)              #   4 articulaciones se queden quietas
        p('intentos_foto', 3)               # 1-dic: intentos por foto (A y B por separado)
        # Poses ensenadas el 30-nov (mm del firmware; marco de la base del brazo)
        p('pose_a', [0.096, -59.525, -76.530])
        p('pose_b', [0.096, -70.445, -99.637])
        p('inclinacion_foto', 33.0)
        p('transporte', [0.0, -33.1, -16.9])
        p('agarre', [738.0, -100.0, 400.0])      # TCP al cerrar la pinza (pieza en su marca)
        p('agarre_entrada_x', 550.0)             # entra a la mesa por aqui, a la altura del agarre
        p('levantar_z', 490.0)                   # (ya no se usa: ver levantar_dz)
        p('levantar_dz', 70.0)                   # 2-dic: con la pieza sube 7 cm sobre la z del agarre
        p('levantar_sale_x', 600.0)
        p('soltar', [690.0, -100.0, 466.0])      # TCP al abrir la pinza en la mesa del UR3
        p('soltar_paso_z', 580.0)                # altura para cruzar el carton del UR3
        p('soltar_salida_x', 600.0)
        p('soltar_sube_z', 600.0)

        self.cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()             # una tarea a la vez
        self.abortar = threading.Event()
        self.ocupado = False
        self.paso = 'LIBRE'
        self.ultimo = 'Rutina lista'
        self.ok = None
        self.ciclos = 0
        self.correccion = None
        self.nav_goal = None

        self.resp_lock = threading.Lock()
        self.resp = None                         # (cmd, dict, t)
        self.resp_ev = threading.Event()
        self.tri_lock = threading.Lock()
        self.tri = None                          # (dict, t)
        self.brazo_estado = ''
        self.js_lock = threading.Lock()
        self.js_hist = []                        # [(t, [q1..q4] en grados)]

        self.pub_cmd = self.create_publisher(String, '/cobot/cmd', 10)
        self.pub_vel = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.pub_estado = self.create_publisher(String, '/rutina/estado', 10)
        # 1-dic: evento en cuanto la pieza queda en la mesa del UR3 (Optix avisa de inmediato)
        self.pub_evento = self.create_publisher(String, '/rutina/evento', 10)
        self.create_subscription(String, '/cobot/respuesta', self.cb_resp, 10,
                                 callback_group=self.cb)
        self.odom = None                         # 3-dic: (x, y, yaw, t) de las ruedas
        self.create_subscription(Odometry, '/tlaloc/wheel/odom_raw', self.cb_odom, 10,
                                 callback_group=self.cb)
        self.create_subscription(String, '/cobot/estado', self.cb_brazo, 10,
                                 callback_group=self.cb)
        self.create_subscription(JointState, '/cobot/joint_states', self.cb_js, 10,
                                 callback_group=self.cb)
        self.create_subscription(String, '/triangulation/result_json', self.cb_tri, 10,
                                 callback_group=self.cb)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb)
        self.cli = {}
        for nombre in ('/tlaloc/arm_motion', '/tlaloc/disarm_motion',
                       '/tlaloc/ajuste_mesa/ajustar_recoger', '/tlaloc/ajuste_mesa/ajustar_ur3',
                       '/tlaloc/ajuste_mesa/retroceder', '/cobot/detener',
                       '/triangulation/reset', '/triangulation/capture',
                       '/triangulation/capture_background', '/triangulation/capture_background_2'):
            self.cli[nombre] = self.create_client(Trigger, nombre, callback_group=self.cb)
        self.cli_nomotion = self.create_client(Empty, '/request_nomotion_update',
                                               callback_group=self.cb)

        tareas = {
            'ciclo': self.t_ciclo, 'ir_recoger': self.t_ir_recoger, 'recoger': self.t_recoger,
            'ir_ur3': self.t_ir_ur3, 'dejar': self.t_dejar, 'ir_inicio': self.t_ir_inicio,
            'fotos': self.t_fotos, 'calibrar_fondos': self.t_calibrar_fondos,
            'calibrar_referencia': self.t_calibrar_referencia,
            'ajustar_recoger': self.t_ajustar_recoger, 'ajustar_ur3': self.t_ajustar_ur3,
            # 2-dic: ensenar agarre / soltar por el MISMO camino de la rutina (holgura del brazo)
            'probar_agarre': self.t_probar_agarre, 'retirar_agarre': self.t_retirar_agarre,
            'probar_soltar': self.t_probar_soltar, 'retirar_soltar': self.t_retirar_soltar,
            'guardar_soltar': self.t_guardar_soltar,
        }
        for nombre, fn in tareas.items():
            self.create_service(Trigger, '/rutina/' + nombre,
                                lambda req, res, n=nombre, f=fn: self.correr(n, f, res),
                                callback_group=self.cb)
        self.create_service(Trigger, '/rutina/detener', self.srv_detener, callback_group=self.cb)
        self.create_timer(0.5, self.publicar_estado, callback_group=self.cb)
        self.cargar_agarre_de_calib()
        self.get_logger().info('RUTINA lista. Zonas: %s. Calibracion de camara: %s' % (
            ', '.join(sorted(leer_zonas(self.g('zonas_archivo')))) or 'ninguna',
            'SI' if self.leer_calib() else 'NO (usa el agarre ensenado)'))

    def cargar_agarre_de_calib(self):
        """1-dic: el agarre ensenado se guarda junto con la referencia de la camara (van juntos:
        el agarre es donde se cierra la pinza con la pieza en el punto de referencia). Al
        arrancar se toma de ~/mapas/rutina_calib.yaml si existe."""
        ruta = os.path.expanduser(self.g('calib_archivo'))
        try:
            with open(ruta, encoding='utf-8') as f:
                ag = (yaml.safe_load(f) or {})['referencia']['agarre_mm']
            ag = [float(v) for v in ag]
            if len(ag) != 3:
                return
            from rclpy.parameter import Parameter
            self.set_parameters([Parameter('agarre', Parameter.Type.DOUBLE_ARRAY, ag)])
            try:                                       # 2-dic: punto de soltar ensenado
                with open(ruta, encoding='utf-8') as f:
                    so = [float(v) for v in (yaml.safe_load(f) or {})['soltar_mm']]
                if len(so) == 3:
                    self.set_parameters([Parameter('soltar', Parameter.Type.DOUBLE_ARRAY, so)])
                    self.get_logger().info('RUTINA: soltar ensenado: %.1f %.1f %.1f mm' % tuple(so))
            except Exception:   # noqa: BLE001
                pass
            self.get_logger().info('RUTINA: agarre ensenado (de la calibracion): %.1f %.1f %.1f mm'
                                   % tuple(ag))
        except Exception:       # noqa: BLE001  (sin archivo o sin agarre: se queda el default)
            pass

    # ================================================================== utilidades
    def g(self, n):
        return self.get_parameter(n).value

    def cb_resp(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.resp_lock:
            self.resp = (d.get('cmd', ''), d, time.monotonic())
        self.resp_ev.set()

    def cb_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom = (p.x, p.y, yaw, time.monotonic())

    def cb_brazo(self, msg):
        self.brazo_estado = msg.data

    def cb_js(self, msg):
        t = time.monotonic()
        q = [math.degrees(v) for v in msg.position]
        with self.js_lock:
            self.js_hist.append((t, q))
            while self.js_hist and t - self.js_hist[0][0] > 3.0:
                self.js_hist.pop(0)

    def esperar_quieto(self, que):
        """Espera a que el brazo deje de oscilar: todas las articulaciones dentro de quieto_tol_deg
        durante quieto_ventana_s (telemetria de la NXP a 10 Hz). Si no se aquieta en quieto_max_s,
        sigue y lo avisa (no es una falla)."""
        tol = float(self.g('quieto_tol_deg'))
        ventana = float(self.g('quieto_ventana_s'))
        t0 = time.monotonic()
        self.dormir(0.3)
        while True:
            ahora = time.monotonic()
            with self.js_lock:
                vent = [q for (t, q) in self.js_hist if ahora - t <= ventana]
            if len(vent) >= 4 and all(max(c) - min(c) <= tol for c in zip(*vent)):
                dt = ahora - t0
                if dt > 1.5:
                    self.info('%s: el brazo tardo %.1f s en quedarse quieto' % (que, dt))
                return
            if ahora - t0 > float(self.g('quieto_max_s')):
                if vent:
                    osc = max(max(c) - min(c) for c in zip(*vent))
                    self.get_logger().warn('RUTINA: %s: el brazo sigue oscilando (%.2f grados); '
                                           'se continua' % (que, osc))
                else:
                    self.get_logger().warn('RUTINA: %s: no llega /cobot/joint_states; se continua'
                                           % que)
                return
            self.dormir(0.1)

    def cb_tri(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        with self.tri_lock:
            self.tri = (d, time.monotonic())

    def publicar_estado(self):
        self.pub_estado.publish(String(data=json.dumps({
            'ocupado': self.ocupado, 'paso': self.paso, 'ultimo': self.ultimo, 'ok': self.ok,
            'ciclos': self.ciclos,
            'correccion_mm': None if self.correccion is None else
            [round(self.correccion[0], 1), round(self.correccion[1], 1)]})))

    def info(self, texto):
        self.ultimo = texto
        self.get_logger().info('RUTINA: ' + texto)

    def revisar(self):
        if self.abortar.is_set():
            raise Detenida('detenida por el usuario')
        if self.paro_activo():
            raise Detenida('se presiono el PARO: rutina cancelada')

    def paro_activo(self):
        """3-dic: con el paro del AMR la rutina se cancela (antes seguia reintentando Nav2)."""
        return bool(self.g('paro_cancela')) and 'paro_amr=True' in self.brazo_estado

    def esperar(self, fut, timeout):
        ev = threading.Event()
        fut.add_done_callback(lambda f: ev.set())
        fin = time.monotonic() + timeout
        while not ev.wait(0.1):
            if time.monotonic() > fin:
                return None
        return fut.result()

    def llamar(self, nombre, timeout=60.0, revisar=True):
        if revisar:
            self.revisar()
        cli = self.cli[nombre]
        if not cli.wait_for_service(timeout_sec=3.0):
            raise Falla('no esta el servicio %s' % nombre)
        r = self.esperar(cli.call_async(Trigger.Request()), timeout)
        if r is None:
            raise Falla('%s no respondio en %.0f s' % (nombre, timeout))
        return r

    def dormir(self, s):
        fin = time.monotonic() + s
        while time.monotonic() < fin:
            self.revisar()
            time.sleep(0.05)

    # ================================================================== tareas
    def correr(self, nombre, fn, res):
        if not self.lock.acquire(blocking=False):
            res.success, res.message = False, 'La rutina esta ocupada en: %s' % self.paso
            return res
        self.abortar.clear()
        self.ocupado, self.ok = True, None
        t0 = time.monotonic()
        try:
            msg = fn() or 'OK'
            res.success, res.message = True, '%s OK (%.0f s): %s' % (nombre, time.monotonic() - t0, msg)
            self.ok = True
        except Detenida as e:
            res.success, res.message = False, '%s DETENIDA en %s: %s' % (nombre, self.paso, e)
            self.ok = False
            self.parar_base()
        except Falla as e:
            res.success, res.message = False, '%s FALLO en %s: %s' % (nombre, self.paso, e)
            self.ok = False
            self.parar_base()
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, '%s ERROR en %s: %r' % (nombre, self.paso, e)
            self.ok = False
            self.parar_base()
        finally:
            self.ultimo = res.message
            if res.success:
                self.get_logger().info('RUTINA: ' + res.message)
            else:
                self.get_logger().error('RUTINA: ' + res.message)
            self.paso = 'LIBRE' if res.success else 'DETENIDA'
            self.ocupado = False
            self.lock.release()
        return res

    def srv_detener(self, req, res):
        self.abortar.set()
        if self.nav_goal is not None:
            try:
                self.nav_goal.cancel_goal_async()
            except Exception:  # noqa: BLE001
                pass
        self.parar_base()
        try:
            self.llamar('/cobot/detener', 5.0, revisar=False)
        except Falla:
            pass
        res.success, res.message = True, 'Rutina detenida (base desarmada, brazo congelado)'
        self.info(res.message)
        return res

    def parar_base(self):
        for _ in range(3):
            self.pub_vel.publish(Twist())
        try:
            self.llamar('/tlaloc/disarm_motion', 5.0, revisar=False)
        except Falla:
            pass

    # ------------------------------------------------------------------ ciclo y pasos
    def t_ciclo(self):
        self.t_ir_recoger()
        self.t_recoger()
        self.t_ir_ur3()
        self.t_dejar()
        self.t_ir_inicio()
        self.ciclos += 1
        return 'ciclo %d completo' % self.ciclos

    def t_ir_recoger(self):
        self.navegar('RECOGER')
        self.ajuste('/tlaloc/ajuste_mesa/ajustar_recoger', 'RECOGER')
        return 'en RECOGER'

    def t_ajustar_recoger(self):
        self.ajuste('/tlaloc/ajuste_mesa/ajustar_recoger', 'RECOGER')
        return 'ajustado en RECOGER'

    def t_ajustar_ur3(self):
        self.ajuste('/tlaloc/ajuste_mesa/ajustar_ur3', 'UR3')
        return 'ajustado en UR3'

    def t_recoger(self):
        """3-dic: despues de levantar, la camara revisa si la pieza sigue en la mesa. Si sigue,
        se vuelve a medir y a agarrar (hasta intentos_recoger veces)."""
        n = max(1, int(self.g('intentos_recoger')))
        for i in range(1, n + 1):
            self.revisar_brazo()
            self.uv_pieza_a = None
            dx, dy, nota = self.correccion_camara()
            self.agarrar(dx, dy)
            tomada = self.verificar_agarre(self.uv_pieza_a)
            if tomada is not False:
                extra = '' if tomada else ', sin verificar'
                return 'pieza tomada (intento %d, correccion x=%+.0f y=%+.0f mm, %s%s)' % (
                    i, dx, dy, nota, extra)
            self.get_logger().warn('RUTINA: la pieza sigue en la mesa (intento %d de %d): '
                                   'se vuelve a medir y agarrar' % (i, n))
        raise Detenida('no se pudo agarrar la pieza en %d intentos (sigue en la mesa)' % n)

    def verificar_agarre(self, uv_antes):
        """Foto A despues de levantar. True = ya no esta en la mesa, False = sigue ahi,
        None = no se pudo saber (se sigue como si la hubiera tomado)."""
        if not bool(self.g('verificar_agarre')) or uv_antes is None:
            return None
        self.paso = 'VERIFICANDO_AGARRE'
        r = None
        try:
            self.ir_pose_foto('A')
            self.llamar_cam('/triangulation/reset')
            r = self.llamar_cam('/triangulation/capture')
            self.llamar_cam('/triangulation/reset')
        except FallaCamara as e:
            self.get_logger().warn('RUTINA: no se pudo verificar el agarre (%s)' % e)
        finally:
            self.gravedad(float(self.g('carga_pieza_kg')))
            self.brazo('paralelo on')
            self.brazo_q(self.g('transporte'), 'carga')
        if r is None:
            return None
        m = re.search(r'centroide \(([-0-9.]+), ([-0-9.]+)\)', r.message)
        if r.success and m:
            d = math.hypot(float(m.group(1)) - uv_antes[0], float(m.group(2)) - uv_antes[1])
            self.info('verificar agarre: blob a %.0f px de donde estaba la pieza' % d)
            return d > float(self.g('verificar_radio_px'))
        if 'no detectado' in r.message:
            self.info('verificar agarre: la mesa esta vacia')
            return True
        self.get_logger().warn('RUTINA: verificar agarre sin resultado: %s' % r.message[:160])
        return None

    def t_ir_ur3(self):
        self.retroceder()
        self.navegar('UR3')
        self.ajuste('/tlaloc/ajuste_mesa/ajustar_ur3', 'UR3')
        return 'en UR3'

    def t_dejar(self):
        self.revisar_brazo()
        self.dejar()
        self.pub_evento.publish(String(data='PIEZA_ENTREGADA'))
        return 'pieza entregada'

    # ------------------------------------------------ 2-dic: ensenar por el camino de la rutina
    def t_probar_agarre(self):
        """Hace el MISMO camino que recoger hasta el agarre, SIN cerrar ni usar la camara."""
        self.revisar_brazo()
        self.brazo('paralelo on')                     # 3-dic: salir de transporte, como recoger
        self.brazo_q(self.g('transporte'), 'rapido')
        self._en_mesa = True
        try:
            self._agarrar(0.0, 0.0, cerrar=False)
        finally:
            self._en_mesa = False
        gx, gy, gz = self.g('agarre')
        return ('pinza ABIERTA en el agarre (%.1f, %.1f, %.1f). Si no queda centrada: '
                'rutina retirar_agarre, ros2 param set /rutina agarre "[x, y, z]" y otra vez '
                'rutina probar_agarre. Al final: rutina retirar_agarre y rutina calibrar_referencia'
                % (gx, gy, gz))

    def t_retirar_agarre(self):
        """Pinza abierta: primero hacia el robot (a la altura del agarre) y luego sube."""
        self.revisar_brazo()
        gx, gy, gz = self.g('agarre')
        sale_x = min(float(self.g('levantar_sale_x')), gx - 100.0)
        self._en_mesa = True
        try:
            self.perfil('fino')
            self.brazo('pinza abrir', PINZA)
            self.brazo_xyz(sale_x, gy, gz)
            self.perfil('rapido')
            self.brazo_xyz(sale_x, gy, gz + float(self.g('levantar_dz')))
            self.brazo_q(self.g('transporte'))
        finally:
            self._en_mesa = False
        return 'brazo en transporte (sin tocar la pieza)'

    def t_probar_soltar(self):
        """Con la pieza en la pinza: MISMO camino que dejar hasta el punto de soltar, SIN abrir."""
        self.revisar_brazo()
        self.brazo('paralelo on')                     # 3-dic: salir de transporte, como dejar
        self.brazo_q(self.g('transporte'), 'carga')
        self._en_mesa = True
        try:
            self._dejar(abrir=False)
        finally:
            self._en_mesa = False
        sx, sy, sz = self.g('soltar')
        return ('pieza en el punto de soltar (%.1f, %.1f, %.1f), SIN abrir. Para corregir: '
                'rutina retirar_soltar, ros2 param set /rutina soltar "[x, y, z]" y otra vez '
                'rutina probar_soltar' % (sx, sy, sz))

    def t_guardar_soltar(self):
        """Guarda el punto de soltar actual en ~/mapas/rutina_calib.yaml (se carga al arrancar)."""
        ruta = os.path.expanduser(self.g('calib_archivo'))
        try:
            with open(ruta, encoding='utf-8') as f:
                datos = yaml.safe_load(f) or {}
        except OSError:
            datos = {}
        sol = [round(float(v), 1) for v in self.g('soltar')]
        datos['soltar_mm'] = sol
        with open(ruta, 'w', encoding='utf-8') as f:
            yaml.safe_dump(datos, f, sort_keys=False)
        return 'soltar guardado: %s mm en %s' % (sol, ruta)

    def t_retirar_soltar(self):
        """Regresa por el mismo camino (con la pieza, sin abrir) hasta transporte."""
        self.revisar_brazo()
        sx, sy, sz = self.g('soltar')
        zp = float(self.g('soltar_paso_z'))
        self._en_mesa = True
        try:
            self.perfil('fino')
            self.brazo_xyz(sx, sy, zp)
            self.perfil('carga')
            for x in (650.0, 550.0, 450.0):
                if x < sx:
                    self.brazo_xyz(x, sy, zp)
            self.brazo_xyz(300.0, sy, zp)
            self.brazo_q(self.g('transporte'))
        finally:
            self._en_mesa = False
        return 'brazo en transporte con la pieza'

    def t_ir_inicio(self):
        self.retroceder()
        self.navegar('INICIO')
        return 'en INICIO'

    def t_fotos(self):
        self.revisar_brazo()
        dx, dy, nota = self.correccion_camara()
        self.brazo_q(self.g('transporte'), 'rapido')
        return 'correccion x=%+.1f y=%+.1f mm (%s). NO se agarro nada' % (dx, dy, nota)

    def t_calibrar_fondos(self):
        self.revisar_brazo()
        self.paso = 'FONDO_A'
        self.ir_pose_foto('A')
        r = self.llamar('/triangulation/capture_background', 15.0)
        if not r.success:
            raise Falla('fondo A: ' + r.message)
        self.paso = 'FONDO_B'
        self.ir_pose_foto('B')
        r2 = self.llamar('/triangulation/capture_background_2', 15.0)
        if not r2.success:
            raise Falla('fondo B: ' + r2.message)
        self.brazo('paralelo on')
        self.brazo_q(self.g('transporte'), 'rapido')
        if 'Guardado en' not in r.message or 'Guardado en' not in r2.message:
            return ('fondos tomados PERO no se guardaron en disco (falta la camara nueva?). '
                    'Ahora pon la pieza en su marca y corre /rutina/calibrar_referencia')
        return 'fondos guardados. Ahora pon la pieza en su marca y corre /rutina/calibrar_referencia'

    def t_calibrar_referencia(self):
        self.revisar_brazo()
        res = self.fotos()
        p = res['point_m']
        du1 = float(res['alignment_shot1']['du'])
        datos = {'referencia': {'punto_m': [float(v) for v in p], 'du1_px': du1,
                                'fecha': datetime.now().isoformat(timespec='seconds'),
                                'agarre_mm': [float(v) for v in self.g('agarre')]}}
        ruta = os.path.expanduser(self.g('calib_archivo'))
        os.makedirs(os.path.dirname(ruta), exist_ok=True)
        if os.path.isfile(ruta):
            try:                                       # 2-dic: conservar el soltar ensenado
                with open(ruta, encoding='utf-8') as f:
                    viejo = yaml.safe_load(f) or {}
                if 'soltar_mm' in viejo:
                    datos['soltar_mm'] = viejo['soltar_mm']
            except Exception:   # noqa: BLE001
                pass
            os.replace(ruta, ruta + '.anterior')
        with open(ruta, 'w', encoding='utf-8') as f:
            yaml.safe_dump(datos, f, sort_keys=False)
        self.brazo('paralelo on')
        self.brazo_q(self.g('transporte'), 'rapido')
        return ('referencia guardada en %s: punto=(%.4f, %.4f, %.4f) m du1=%.1f px'
                % (ruta, p[0], p[1], p[2], du1))

    # ------------------------------------------------------------------ base
    def armar(self):
        self.paso = 'ARMANDO'
        r = None
        for _ in range(10):
            r = self.llamar('/tlaloc/arm_motion', 10.0)
            if r.success:
                break
            self.dormir(2.0)
        if r is None or not r.success:
            raise Falla('no se pudo armar la base: %s' % (r.message if r else '?'))
        for _ in range(5):                       # el gate exige un CERO antes de moverse
            self.pub_vel.publish(Twist())
            time.sleep(0.1)

    def desarmar(self):
        for _ in range(3):
            self.pub_vel.publish(Twist())
        self.llamar('/tlaloc/disarm_motion', 10.0, revisar=False)

    def nomotion(self, n=6):
        if not self.cli_nomotion.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('No esta /request_nomotion_update (AMCL)')
            return
        for _ in range(n):
            self.esperar(self.cli_nomotion.call_async(Empty.Request()), 3.0)
            self.dormir(0.4)

    def navegar(self, zona):
        zonas = leer_zonas(self.g('zonas_archivo'))
        if zona not in zonas:
            raise Falla('la zona %s no tiene coordenadas en zonas.yaml' % zona)
        x, y, yaw = zonas[zona]
        self.armar()
        intentos = int(self.g('reintentos_nav')) + 1
        for i in range(intentos):
            self.paso = 'YENDO_A_%s' % zona + ('' if i == 0 else '_REINTENTO_%d' % i)
            self.info('Nav2 -> %s (%.2f, %.2f, %.0f grados)' % (zona, x, y, math.degrees(yaw)))
            estado = self.meta_nav(x, y, yaw)
            if estado == GoalStatus.STATUS_SUCCEEDED:
                self.paso = 'EN_%s' % zona
                self.nomotion()
                return
            self.get_logger().warn('RUTINA: Nav2 no llego a %s (estado %s)' % (zona, estado))
            self.nomotion()
            self.armar()
        raise Falla('Nav2 no pudo llegar a %s despues de %d intentos' % (zona, intentos))

    def meta_nav(self, x, y, yaw):
        self.revisar()
        if not self.nav.wait_for_server(timeout_sec=5.0):
            raise Falla('Nav2 no esta activo')
        meta = NavigateToPose.Goal()
        meta.pose.header.frame_id = 'map'
        meta.pose.header.stamp = self.get_clock().now().to_msg()
        meta.pose.pose.position.x = x
        meta.pose.pose.position.y = y
        meta.pose.pose.orientation.z = math.sin(yaw / 2.0)
        meta.pose.pose.orientation.w = math.cos(yaw / 2.0)
        gh = self.esperar(self.nav.send_goal_async(meta), 10.0)
        if gh is None or not gh.accepted:
            self.dormir(2.0)
            return GoalStatus.STATUS_ABORTED     # p.ej. AMCL sin pose todavia: se reintenta
        self.nav_goal = gh
        fut = gh.get_result_async()
        fin = time.monotonic() + float(self.g('timeout_nav_s'))
        try:
            while not fut.done():
                if self.abortar.is_set() or self.paro_activo():
                    gh.cancel_goal_async()
                    self.revisar()
                    raise Detenida('detenida por el usuario')
                if time.monotonic() > fin:
                    gh.cancel_goal_async()
                    return GoalStatus.STATUS_ABORTED
                time.sleep(0.1)
        finally:
            self.nav_goal = None
        return fut.result().status

    def ajuste(self, servicio, zona=None):
        self.paso = 'AJUSTE_FINO'
        self.armar()
        r = self.llamar(servicio, 60.0)
        if not r.success and zona and 'demasiado grande' in r.message:
            # 1-dic: Nav2 "llego" pero AMCL estaba corrido (UR3: 13 cm y 16 grados). Se deja
            # que AMCL se corrija quieto, se repite la meta y luego el ajuste.
            self.get_logger().warn('RUTINA: %s; se relocaliza y se repite la meta' % r.message)
            self.desarmar()
            self.nomotion(12)
            self.navegar(zona)
            self.paso = 'AJUSTE_FINO'
            self.armar()
            r = self.llamar(servicio, 60.0)
        if not r.success:
            # un segundo intento (p.ej. se acabo el tiempo a 1-2 mm)
            self.armar()
            r = self.llamar(servicio, 60.0)
        self.desarmar()
        if not r.success:
            raise Falla('ajuste fino: ' + r.message)
        self.info('ajuste fino ' + r.message)

    def retroceder(self):
        self.paso = 'RETROCEDIENDO'
        self.armar()
        r = self.llamar('/tlaloc/ajuste_mesa/retroceder', 30.0)
        if not r.success:
            raise Falla('retroceder: ' + r.message)

    # ------------------------------------------------------------------ brazo
    def revisar_brazo(self):
        if 'homing=True' not in self.brazo_estado:
            raise Falla('el brazo no tiene homing (o no llega /cobot/estado)')
        if 'paro_amr=True' in self.brazo_estado:
            raise Falla('paro del AMR activo')
        self.desarmar()                     # la base no se mueve mientras el brazo trabaja

    def brazo(self, cmd, esperar=None, timeout=None, reintentar=True):
        """Manda un comando a la NXP por /cobot/cmd y espera /cobot/respuesta."""
        self.revisar()
        timeout = float(timeout or self.g('timeout_brazo_s'))
        for intento in range(3):
            self.resp_ev.clear()
            t_envio = time.monotonic()
            self.pub_cmd.publish(String(data=cmd))
            fin = t_envio + timeout
            d = None
            while time.monotonic() < fin:
                if self.abortar.is_set():
                    raise Detenida('detenida por el usuario')
                self.resp_ev.wait(0.1)
                with self.resp_lock:
                    r = self.resp
                if r is not None and r[0] == cmd and r[2] >= t_envio:
                    d = r[1]
                    break
                self.resp_ev.clear()
            if d is None:
                raise Falla('brazo "%s": sin respuesta en %.0f s' % (cmd, timeout))
            texto = ' | '.join(d.get('lineas', []))
            bien = d.get('ok') and (esperar is None or any(e in texto for e in esperar))
            if bien:
                return texto
            # 1-dic: con gravedad la NXP manda la trayectoria punto por punto y una sola trama CAN
            # fallida ([TX FAIL]) corta el movimiento: los comandos ABSOLUTOS (q, xyz) se repiten
            # hasta 2 veces (repetir un absoluto es seguro: va al mismo destino).
            # 2-dic: problema de CAN / motor (no de "no llego"): no se repite, se avisa claro.
            if 'PERDIDO' in texto or 'sin salir por CAN' in texto or 'retencion NO verificada' in texto:
                raise Falla('PROBLEMA DE CAN O DE MOTOR (no de posicion) en "%s": %s'
                            % (cmd, texto[-300:]))
            if reintentar and intento < 2 and ('INCOMPLETO' in texto or 'ocupad' in texto):
                self.get_logger().warn('RUTINA: "%s" -> %s; se repite una vez' % (cmd, texto[-120:]))
                self.dormir(1.0)
                continue
            raise Falla('brazo "%s": %s' % (cmd, texto[-300:] or 'sin texto'))
        raise Falla('brazo "%s": no termino' % cmd)

    def gravedad(self, carga_kg=None):
        """Enciende la gravedad de la NXP y le dice cuanto pesa lo que lleva la pinza.
        Si el firmware no tiene el comando, solo avisa (no detiene la rutina)."""
        if not bool(self.g('usar_gravedad')):
            return
        try:
            self.brazo('gravedad on', reintentar=False)
            if carga_kg is not None:
                self.brazo('gravedad carga %.2f' % float(carga_kg), reintentar=False)
        except Falla as e:
            self.get_logger().warn('RUTINA: gravedad no disponible (%s)' % str(e)[-120:])

    def gravedad_off_fotos(self):
        """1-dic: las fotos A/B se toman SIN gravedad. La geometria A->B de la camara
        (baseline_m / rotation_deg de hw_triangulation) se midio el 30-nov sin gravedad; con ella
        el brazo se cae distinto en A y en B y la toma 2 queda ~8 px fuera de su epipolar.
        agarrar() la vuelve a encender (gravedad(0.0))."""
        if not bool(self.g('usar_gravedad')) or not bool(self.g('fotos_sin_gravedad')):
            return
        try:
            self.brazo('gravedad off', reintentar=False)
        except Falla as e:
            self.get_logger().warn('RUTINA: no se pudo apagar la gravedad (%s)' % str(e)[-120:])

    def perfil(self, nombre):
        v, a = self.g('perfil_' + nombre)
        self.brazo('perfil %.0f %.0f' % (v, a))
        vm = float(self.g('velmin_mesa' if getattr(self, '_en_mesa', False) else 'velmin_normal'))
        if vm != getattr(self, '_velmin', None):
            try:
                self.brazo('velmin %.1f' % vm, reintentar=False)
                self._velmin = vm
            except Falla as e:          # firmware sin VELMIN: se sigue igual que antes
                self._velmin = vm
                self.get_logger().warn('RUTINA: velmin no disponible (%s)' % str(e)[-80:])

    def brazo_q(self, q, perfil=None):
        if perfil:
            self.perfil(perfil)
        self.brazo('q %.3f %.3f %.3f' % tuple(q), MOVIO)

    def brazo_xyz(self, x, y, z):
        self.brazo('xyz %.1f %.1f %.1f' % (x, y, z), MOVIO)

    def ir_pose_foto(self, cual):
        self.gravedad_off_fotos()
        self.perfil('rapido')
        if cual == 'A':
            self.brazo('paralelo on')
            # 1-dic: llegar SIEMPRE a la pose A desde la de transporte. El juego de los reductores
            # hace que la camara quede ~1 grado distinta segun desde donde se llega (los fondos
            # salieron 24 px corridos contra las tomas).
            self.brazo_q(self.g('transporte'))
            self.brazo_q(self.g('pose_a'))
        else:
            self.brazo_q(self.g('pose_b'))
        self.brazo('paralelo off')
        self.inclinar_muneca(float(self.g('inclinacion_foto')))
        self.dormir(float(self.g('espera_foto_s')))
        self.esperar_quieto('foto %s' % cual)

    def leer_q4(self):
        import re
        texto = self.brazo('angulos')
        m = re.search(r'q4=(-?\d+)', texto)
        if m is None:
            raise Falla('no pude leer q4 con "angulos": %s' % texto[-150:])
        return int(m.group(1)) / 1000.0

    def inclinar_muneca(self, grados):
        """multi es RELATIVO: nunca se repite a ciegas. Se mide q4 antes y despues y, si quedo
        INCOMPLETO, solo se manda lo que falta."""
        q4_meta = self.leer_q4() + grados
        falta = grados
        # 1-dic: hasta 3 intentos. Cada uno manda SOLO lo que falta segun q4 MEDIDO (nunca se
        # repite el relativo a ciegas). Con gravedad, un [TX FAIL] puede cortar el movimiento
        # al empezar (la muneca no se mueve nada).
        for _ in range(3):
            if abs(falta) <= 0.3:
                break
            if abs(falta) > abs(grados) + 5.0:
                raise Falla('q4 fuera de lo esperado (falta %.1f grados): no se corrige a ciegas' % falta)
            try:
                self.brazo('multi 4 %.2f' % falta, MOVIO, reintentar=False)
            except Falla as e:
                if 'INCOMPLETO' not in str(e):
                    raise
                self.get_logger().warn('RUTINA: muneca INCOMPLETO (%s); se mide y se manda lo que falta'
                                       % str(e)[-90:])
                self.dormir(0.5)
            falta = q4_meta - self.leer_q4()
        if abs(falta) > 1.0:
            raise Falla('la muneca quedo a %.1f grados de la inclinacion de la foto' % falta)

    # ------------------------------------------------------------------ camara
    # ------------------------------------------------------------------ 3-dic: centrar de lado
    def centrar_lateral(self, du_ref):
        """Con la camara en la pose A mide cuanto se corrio el robot de lado (du de la foto contra
        el fondo) y lo corrige moviendo la base de lado (ruedas mecanum). Con el robot donde se
        calibro, la foto se parece al fondo (cc ~0.97) y la medida de la pieza es estable."""
        if not bool(self.g('centrar_lateral')):
            return
        total = 0.0
        n = max(1, int(self.g('centrar_intentos')))
        for i in range(n + 1):
            self.paso = 'CENTRAR'
            self.ir_pose_foto('A')
            self.dormir(0.5)
            du = self.medir_du_a()
            err = du - float(du_ref)
            self.info('centrar: du=%.1f px (ref %.1f) -> %+.1f px, movido %.1f cm'
                      % (du, du_ref, err, 100.0 * total))
            if abs(err) <= float(self.g('centrar_tol_px')) or i == n:
                break
            # du mas negativo = la escena se fue a la izquierda = el robot quedo a la derecha:
            # moverse a la izquierda (+y en la base).
            dy = -err * float(self.g('centrar_m_por_px'))
            pmax = float(self.g('centrar_paso_max_m'))
            dy = max(-pmax, min(pmax, dy))
            if abs(total + dy) > float(self.g('centrar_max_m')):
                raise Detenida('centrar: haria falta moverse mas de %.0f cm de lado; revisa el '
                               'estacionamiento' % (100.0 * float(self.g('centrar_max_m'))))
            self.mover_lado(dy)
            total += dy
        if total:
            # el brazo a transporte (no tapar el LiDAR) y otra vez distancia/angulo a la mesa
            self.brazo('paralelo on')
            self.brazo_q(self.g('transporte'), 'rapido')
            self.ajuste('/tlaloc/ajuste_mesa/ajustar_recoger')

    def medir_du_a(self):
        """Toma 1 de la camara y lee su alineacion (se guarda aunque la toma se rechace)."""
        t0 = time.time()
        self.llamar_cam('/triangulation/reset')
        r = self.llamar_cam('/triangulation/capture')
        carpeta = os.path.expanduser(self.g('debug_camara'))
        fs = [os.path.join(carpeta, f) for f in os.listdir(carpeta) if f.endswith('_shot1.json')]
        fs = [f for f in fs if os.path.getmtime(f) >= t0 - 0.5]
        if not fs:
            raise FallaCamara('centrar: no se guardo la foto A (%s)' % r.message[:120])
        ultimo = max(fs, key=os.path.getmtime)
        with open(ultimo, encoding='utf-8') as f:
            al = json.load(f).get('alignment') or {}
        self.llamar_cam('/triangulation/reset')
        du, score = self.du_por_plantilla(ultimo.replace('.json', '_raw.png'),
                                          os.path.join(carpeta, 'fondos', 'fondo1.png'))
        self.info('centrar: plantilla du=%.0f (score %.2f), ECC du=%.1f (cc %.2f)'
                  % (du, score, float(al.get('du', 0.0)), float(al.get('cc', 0.0))))
        if score < float(self.g('centrar_min_cc')):
            raise FallaCamara('centrar: la foto A no se parece al fondo (score %.2f)' % score)
        return du

    @staticmethod
    def du_por_plantilla(ruta_foto, ruta_fondo):
        """Busca una franja de mesa del fondo (abajo de las cruces, sin pieza) en la foto:
        corrimiento horizontal en px (como du de la alineacion). Aguanta +-250 px."""
        import cv2
        foto, fondo = cv2.imread(ruta_foto), cv2.imread(ruta_fondo)
        if foto is None or fondo is None:
            raise FallaCamara('centrar: no pude leer %s o %s' % (ruta_foto, ruta_fondo))
        g = [cv2.GaussianBlur(cv2.cvtColor(x, cv2.COLOR_BGR2GRAY), (0, 0), 2) for x in (foto, fondo)]
        h, w = g[0].shape
        y0, y1 = int(0.62 * h), h - 75
        x0, x1 = int(0.32 * w), int(0.80 * w)
        ys0, ys1 = max(0, y0 - 60), min(h, y1 + 60)
        xs0, xs1 = max(0, x0 - 260), min(w, x1 + 260)
        res = cv2.matchTemplate(g[0][ys0:ys1, xs0:xs1], g[1][y0:y1, x0:x1], cv2.TM_CCOEFF_NORMED)
        _, score, _, loc = cv2.minMaxLoc(res)
        return float(xs0 + loc[0] - x0), float(score)

    def mover_lado(self, dy):
        """Mueve la base dy metros de lado (+ = izquierda). 3-dic: con la odometria de las ruedas:
        empuja hasta avanzar dy; si en 0.5 s no avanzo (friccion), sube la velocidad. Sin
        odometria, lazo abierto como antes. La camara corrige lo que falte."""
        self.paso = 'CENTRAR_BASE'
        v = float(self.g('centrar_v'))
        vmax = max(v, float(self.g('centrar_v_max')))
        self.info('centrar: muevo la base %.1f cm a la %s' % (100.0 * abs(dy),
                                                             'izquierda' if dy > 0 else 'derecha'))
        o = self.odom
        usar_odom = o is not None and time.monotonic() - o[3] < 1.0
        self.armar()
        movido = 0.0
        try:
            t0 = time.monotonic()
            t_ref, d_ref = t0, 0.0
            fin = t0 + (abs(dy) / v if not usar_odom else abs(dy) / 0.02 + 3.0)
            while time.monotonic() < fin:
                self.revisar()
                if usar_odom:
                    x0, y0, yaw0 = o[0], o[1], o[2]
                    a = self.odom
                    movido = -(a[0] - x0) * math.sin(yaw0) + (a[1] - y0) * math.cos(yaw0)
                    if abs(movido) >= abs(dy) - 0.002 or movido * dy < -0.01:
                        break
                    if time.monotonic() - t_ref > 0.5:
                        if abs(movido) - d_ref < 0.002:      # atorado: mas velocidad
                            v = min(v * 1.3, vmax)
                        t_ref, d_ref = time.monotonic(), abs(movido)
                tw = Twist()
                tw.linear.y = math.copysign(v, dy)
                self.pub_vel.publish(tw)
                time.sleep(0.05)
        finally:
            self.desarmar()
        if usar_odom:
            self.info('centrar: ruedas dicen %.1f cm (v final %.2f m/s)' % (100.0 * movido, v))
        self.dormir(0.8)

    def fotos(self):
        """Foto A y foto B. Cada foto se reintenta por separado (intentos_foto veces): si la A
        salio bien y la B no, se conserva la A y solo se repite la B (el nodo de la camara guarda
        la toma 1 hasta que llega una toma 2 buena). Cada reintento vuelve a llevar el brazo a la
        pose y espera 1 s mas para que deje de vibrar."""
        n = max(1, int(self.g('intentos_foto')))
        for i in range(1, n + 1):
            self.paso = 'FOTO_A'
            self.ir_pose_foto('A')
            self.dormir(0.0 if i == 1 else 1.0)
            self.llamar_cam('/triangulation/reset')
            r = self.llamar_cam('/triangulation/capture')
            if r.success and 'Toma 1 guardada' in r.message:
                break
            if i == n:
                raise FallaCamara('foto A (%d intentos): %s' % (n, r.message))
            self.get_logger().warn('RUTINA: foto A fallida (intento %d de %d): %s'
                                   % (i, n, r.message[:160]))
        for i in range(1, n + 1):
            self.paso = 'FOTO_B'
            self.ir_pose_foto('B')
            self.dormir(0.0 if i == 1 else 1.0)
            t0 = time.monotonic()
            r = self.llamar_cam('/triangulation/capture')
            if r.success:
                fin = time.monotonic() + 3.0
                while time.monotonic() < fin:
                    with self.tri_lock:
                        t = self.tri
                    if t is not None and t[1] >= t0:
                        self.info('camara: ' + r.message)
                        return t[0]
                    time.sleep(0.05)
                raise FallaCamara('la camara no publico /triangulation/result_json '
                                  '(falta la version nueva?)')
            if i == n:
                raise FallaCamara('foto B (%d intentos, la A se conservo): %s' % (n, r.message))
            self.get_logger().warn('RUTINA: foto B fallida (intento %d de %d, se conserva la A): %s'
                                   % (i, n, r.message[:160]))
        raise FallaCamara('sin resultado de la camara')

    def llamar_cam(self, nombre):
        try:
            return self.llamar(nombre, 15.0)
        except Falla as e:
            raise FallaCamara(str(e))

    def leer_calib(self):
        ruta = os.path.expanduser(self.g('calib_archivo'))
        if not os.path.isfile(ruta):
            return None
        try:
            with open(ruta, encoding='utf-8') as f:
                d = yaml.safe_load(f) or {}
            ref = d['referencia']
            return [float(v) for v in ref['punto_m']], float(ref.get('du1_px', 0.0))
        except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
            return None

    def correccion_camara(self):
        """Devuelve (dx, dy, nota) en mm para sumar al agarre ensenado. Deja el brazo en la
        pose de transporte."""
        self.correccion = None
        if not bool(self.g('usar_camara')):
            self.brazo_q(self.g('transporte'), 'rapido')
            return 0.0, 0.0, 'camara apagada'
        calib = self.leer_calib()
        try:
            if calib is None:
                raise FallaCamara('no hay referencia de camara (correr /rutina/calibrar_referencia)')
            self.centrar_lateral(calib[1])
            res = self.fotos()
            self.uv_pieza_a = res.get('uv1_raw')     # 3-dic: para verificar el agarre
            dx, dy, dz = self.calcular_correccion(res, calib)
            k = float(self.g('escala_correccion'))
            t = math.radians(float(self.g('rot_correccion_deg')))
            dx, dy = (k * (math.cos(t) * dx - math.sin(t) * dy),
                      k * (math.sin(t) * dx + math.cos(t) * dy))
            self.info('correccion camara: dx=%+.1f dy=%+.1f (dz=%+.1f) mm' % (dx, dy, dz))
            if abs(dz) > 1000.0 * float(self.g('max_correccion_z_m')):
                raise FallaCamara('la foto no cuadra (la pieza cambiaria %.0f mm de altura)' % dz)
            if math.hypot(dx, dy) > 1000.0 * float(self.g('max_correccion_m')):
                self.brazo('paralelo on')
                self.brazo_q(self.g('transporte'), 'rapido')
                raise Detenida('la pieza esta a %.0f mm de donde se espera (max %.0f): '
                               'revisa la pieza y el estacionamiento' % (
                                   math.hypot(dx, dy), 1000.0 * float(self.g('max_correccion_m'))))
            nota = 'camara'
        except FallaCamara as e:
            if not bool(self.g('sin_camara_usa_aprendido')):
                self.brazo('paralelo on')
                self.brazo_q(self.g('transporte'), 'rapido')
                raise Detenida('la camara no pudo medir la pieza (%s). No se agarro nada' % e)
            self.get_logger().warn('RUTINA: camara sin resultado (%s): uso el agarre ensenado' % e)
            dx, dy, nota = 0.0, 0.0, 'SIN camara: %s' % e
        self.correccion = (dx, dy)
        self.brazo('paralelo on')
        self.brazo_q(self.g('transporte'), 'rapido')
        return dx, dy, nota

    def calcular_correccion(self, res, calib):
        ref, du1_ref = calib
        p = [float(v) for v in res['point_m']]
        du1 = float(res['alignment_shot1']['du'])
        fx = float(res['K'][0][0])
        d = [p[i] - ref[i] for i in range(3)]
        d[0] += float(self.g("factor_corrimiento")) * (du1 - du1_ref) * p[2] / fx
        a = math.radians(float(self.g('cam_pitch_deg')))
        s, c = math.sin(a), math.cos(a)
        # Camara (x der, y abajo, z al frente) inclinada 'a' hacia abajo -> brazo (x frente,
        # y izq, z arriba):  R = [[0, -s, c], [-1, 0, 0], [0, -c, -s]]
        bx = -s * d[1] + c * d[2]
        by = d[0]                 # 3-dic: en el brazo IZQUIERDA es y NEGATIVA (probado)
        bz = -c * d[1] - s * d[2]
        return 1000.0 * bx, 1000.0 * by, 1000.0 * bz

    # ------------------------------------------------------------------ secuencias ensenadas
    def agarrar(self, dx, dy):
        self._en_mesa = True                          # 2-dic: velmin_mesa en toda la secuencia
        try:
            self._agarrar(dx, dy)
        finally:
            self._en_mesa = False

    def dejar(self):
        self._en_mesa = True
        try:
            self._dejar()
        finally:
            self._en_mesa = False

    def _agarrar(self, dx, dy, cerrar=True):
        gx, gy, gz = self.g('agarre')
        gx, gy = gx + dx, gy + dy
        # 1-dic: la pieza puede estar en toda el area: entrar SIEMPRE al menos 15 cm antes de
        # ella (si esta mas cerca que la entrada, los dedos la golpearian al moverse de lado).
        ex = min(float(self.g('agarre_entrada_x')), gx - 150.0)
        sale_x = min(float(self.g('levantar_sale_x')), gx - 100.0)
        self.paso = 'AGARRANDO'
        self.perfil('rapido')
        self.brazo('paralelo on')
        self.gravedad(0.0)                            # pinza vacia
        self.brazo_xyz(ex, -75.0, gz)                 # entra a la mesa a la altura del agarre
        self.brazo('pinza abrir', PINZA)
        self.brazo_xyz(ex, gy, gz)
        self.perfil('fino')
        self.brazo_xyz(gx, gy, gz)                    # avanza hasta el poste
        if not cerrar:                                # 2-dic: probar_agarre
            return
        self.esperar_quieto('agarre')
        self.brazo('pinza cerrar', PINZA)
        self.dormir(0.8)
        self.gravedad(float(self.g('carga_pieza_kg')))   # ya lleva la pieza
        self.paso = 'LEVANTANDO'
        self.perfil('carga')
        lz = gz + float(self.g('levantar_dz'))
        self.brazo_xyz(gx, gy, lz)
        self.brazo_xyz(sale_x, gy, lz)
        self.brazo_q(self.g('transporte'))
        self.info('pieza arriba, brazo en transporte')

    def _dejar(self, abrir=True):
        sx, sy, sz = self.g('soltar')
        zp = float(self.g('soltar_paso_z'))
        self.paso = 'DEJANDO'
        self.perfil('carga')
        self.brazo('paralelo on')
        self.brazo_xyz(300.0, -75.0, zp)              # sube primero: cruzar el carton
        self.brazo_xyz(300.0, sy, zp)
        for x in (450.0, 550.0, 650.0):
            if x < sx:
                self.brazo_xyz(x, sy, zp)
        self.brazo_xyz(sx, sy, zp)
        self.perfil('fino')
        self.brazo_xyz(sx, sy, sz)                    # baja hasta ~0.5 cm de la mesa
        if not abrir:                                 # 2-dic: probar_soltar
            return
        self.esperar_quieto('soltar')
        self.brazo('pinza abrir', PINZA)
        self.dormir(0.5)
        self.gravedad(0.0)                            # ya no lleva la pieza
        self.paso = 'SALIENDO_UR3'
        sal = float(self.g('soltar_salida_x'))
        self.brazo_xyz((sx + sal) / 2.0, sy, sz)      # sale en horizontal (no golpear la pieza)
        self.brazo_xyz(sal, sy, sz)
        self.perfil('rapido')
        self.brazo_xyz(sal, sy, float(self.g('soltar_sube_z')))
        self.brazo_xyz(300.0, sy, float(self.g('soltar_sube_z')))
        self.brazo_q(self.g('transporte'))
        self.brazo('pinza cerrar', PINZA)
        self.info('pieza entregada, brazo en transporte')


def main():
    rclpy.init()
    nodo = Rutina()
    ex = MultiThreadedExecutor(num_threads=8)
    ex.add_node(nodo)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
