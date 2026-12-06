"""brazo_nxp: puente ROS 2 <-> firmware del cobot (S32K312, CAN_MOTORFinal) por USB.

El firmware nuevo hace TODO en la NXP: cinematica, revision de choques, homing con sensores Hall
y la pinza. Este nodo solo manda comandos de texto con verificacion ($comando*HH) y lee lo que
contesta. No calcula cinematica (el cobot_bridge viejo queda sin usar).

Secuencia de arranque (servicio /cobot/inicializar, o inicializar_al_arrancar:=true):
    1. PINZA CERRAR      (la pinza cerrada estorba menos)
    2. HOMING TODOS      (J4 -> J3 -> J2 -> J1 con los sensores Hall; los imanes = pose de trabajo)
    3. IR TRABAJO        (pose de trabajo: tapa poco el LiDAR)

Servicios (std_srvs/Trigger, cada uno espera a que la NXP termine):
    /cobot/inicializar   pinza cerrar + homing todos + ir trabajo
    /cobot/homing        homing todos
    /cobot/trabajo       ir trabajo
    /cobot/pinza_abrir   /cobot/pinza_cerrar
    /cobot/detener       '!' : congela y SOSTIENE los ejes
    /cobot/rearmar       libera el paro de la NXP (no si el paro del AMR esta activo)

Topicos:
    /cobot/joint_states (JointState, rad)  q1..q4 desde el cero del homing (solo con homing)
    (NO se publica en /tlaloc/joint_states: mecanum_odometry lee las ruedas de ahi y un mensaje
     solo con el brazo la invalida -> "Velocidades incompletas" -> gate BLOQUEADO. 29-nov.)
    /cobot/en_trabajo   (Bool)             TRUE si el brazo esta en la pose de trabajo (+-3 grados)
    /cobot/estado       (String)           resumen legible
    /cobot/cmd          (String, entrada)  comando de texto libre para la consola de la NXP
                                           (ej. "angulos", "soltar", "q 0 -27 -2.1"); solo si
                                           permitir_cmd_texto:=true. Lo que conteste la NXP sale
                                           en el log del nodo (lineas "NXP: ...").
    /cobot/respuesta    (String, salida)   JSON al terminar cada comando de /cobot/cmd:
                                           {"cmd": ..., "ok": true/false, "lineas": [...]}
                                           ok=false si hubo palabras de falla, ocupado o paro.
                                           Lo usa el nodo rutina.

Al arrancar (30-nov): si la NXP ya tiene homing (no se apago el brazo), el nodo lo detecta
con "referencias" + "angulos" y queda homing=True sin repetir el homing.

Seguridad: /tlaloc/estop = True -> '!' + PARO a la NXP. El rearme siempre es manual.
Watchdog de la NXP: este nodo manda un byte cada 200 ms; si el nodo muere, el brazo se congela.
"""
import re
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

try:
    import serial
except ImportError:
    serial = None

NOMBRES = ['cobot_q1', 'cobot_q2', 'cobot_q3', 'cobot_q4']
EJE_ID = [1, 2, 3, 4]                         # motor CAN de q1..q4 (igual que el firmware)
Q_TRABAJO = [0.0, -29.8, -2.1, 0.0]           # grados, igual que Q_TRABAJO del firmware
TOL_TRABAJO = 3.0                              # grados
GRAD = 3.141592653589793 / 180.0

# Que cuenta como exito o falla de cada operacion (texto que imprime el firmware).
OK_PINZA = ('[PINZA] posicion',)
OK_HOMING = ('HOMING COMPLETADO',)
OK_MOVER = ('[MOVE] OK', 'El brazo ya esta ahi')
FALLAS = ('NO POSIBLE', 'INCOMPLETO', '[MOVE] PARO', '[CHOQUE]', 'Sin referencia', 'Sin encoder',
          'PROVISIONAL', 'Paro activo', 'No se mueve', 'incompletos', 'no responde', 'PWM no iniciado',
          '$ERR', 'primero HOMING', 'invalidos', 'Sin motor seleccionado', 'PARO activo',
          'rearmar antes', 'Rechazado', 'Ocupado', 'fuera de alcance', 'Uso:',
          'Comando/argumentos invalidos')
PROMPT = re.compile(r'CAN\[[^\]]*\]> ?')
MARCA_PROMPT = '<<PROMPT>>'


def trama(comando: str) -> bytes:
    x = 0
    for c in comando.encode('ascii'):
        x ^= c
    return f'${comando}*{x:02X}\r\n'.encode('ascii')


class BrazoNxp(Node):
    def __init__(self):
        super().__init__('brazo_nxp')
        self.declare_parameter('puerto', '/dev/ttyACM0')
        self.declare_parameter('baud', 460800)
        self.declare_parameter('tele_hz', 10)
        self.declare_parameter('wd_ms', 1000)
        # Perfil de movimiento (grados/s y grados/s2 del eje de salida). El firmware arranca en
        # 20 y 40; el cobot_bridge viejo usaba 5 y 10 (igual que el .m del gemelo).
        self.declare_parameter('perfil_vel', 20.0)     # 2-dic: ganancias nuevas, 20/40 probado OK
        self.declare_parameter('perfil_acel', 40.0)
        self.declare_parameter('gravedad', True)       # 1-dic: compensacion de gravedad de la NXP
        self.declare_parameter('gravedad_factor', 0.75) #  2-dic: 1.0 compensaba de mas (medido)
        self.declare_parameter('inicializar_al_arrancar', False)
        self.declare_parameter('permitir_cmd_texto', False)
        self.declare_parameter('timeout_homing_s', 300.0)
        self.declare_parameter('timeout_mover_s', 90.0)

        self.cb = ReentrantCallbackGroup()
        self.lock_tx = threading.Lock()
        self.lock_op = threading.Lock()        # una operacion a la vez
        self.lineas = []                       # transcripcion de la operacion en curso
        self.prompt = threading.Event()        # la NXP termino el comando (imprimio el indicador)
        self.cero = None                       # grados de salida que equivalen a q = 0 (por eje)
        self.pos = {}                          # id -> grados de salida (telemetria @E)
        self.pinza = None
        self.paro_amr = False
        self.homing_ok = False
        self.homing_nxp = False                # la NXP dice que ya tiene homing (al arrancar)
        self.ultimo = 'sin operaciones'
        self.ocupado = False

        self.pub_js = self.create_publisher(JointState, '/cobot/joint_states', 10)
        self.pub_trabajo = self.create_publisher(Bool, '/cobot/en_trabajo', 10)
        self.pub_estado = self.create_publisher(String, '/cobot/estado', 10)
        self.pub_resp = self.create_publisher(String, '/cobot/respuesta', 10)
        self.create_subscription(Bool, '/tlaloc/estop', self.cb_estop, 10, callback_group=self.cb)
        if bool(self.get_parameter('permitir_cmd_texto').value):
            self.create_subscription(String, '/cobot/cmd', self.cb_cmd, 10, callback_group=self.cb)
        for nombre, fn in (('inicializar', self.srv_inicializar), ('homing', self.srv_homing),
                           ('trabajo', self.srv_trabajo), ('pinza_abrir', self.srv_pinza_abrir),
                           ('pinza_cerrar', self.srv_pinza_cerrar), ('detener', self.srv_detener),
                           ('rearmar', self.srv_rearmar)):
            self.create_service(Trigger, '/cobot/' + nombre, fn, callback_group=self.cb)
        self.create_timer(0.5, self.publicar_estado, callback_group=self.cb)

        if serial is None:
            raise RuntimeError('Falta pyserial: sudo apt install python3-serial')
        puerto = str(self.get_parameter('puerto').value)
        self.ser = serial.Serial(puerto, int(self.get_parameter('baud').value), timeout=0.05)
        threading.Thread(target=self.hilo_lectura, daemon=True).start()
        time.sleep(0.3)
        # Primero una linea vacia: descarta lo que la NXP tuviera a medias en su consola.
        self.escribir(b'\r\n')
        time.sleep(0.5)
        for c in ('eco 0', 'tele %d' % int(self.get_parameter('tele_hz').value),
                  'wd %d' % int(self.get_parameter('wd_ms').value),
                  'perfil %.0f %.0f' % (float(self.get_parameter('perfil_vel').value),
                                        float(self.get_parameter('perfil_acel').value)),
                  'gravedad factor %.2f' % float(self.get_parameter('gravedad_factor').value),
                  'gravedad carga 0',
                  'gravedad on' if bool(self.get_parameter('gravedad').value) else 'gravedad off'):
            self.enviar(c)
            time.sleep(0.2)
        threading.Thread(target=self.hilo_latido, daemon=True).start()
        self.get_logger().info('Conectado a la NXP del brazo en %s' % puerto)
        time.sleep(0.5)
        if self.detectar_homing():
            self.get_logger().info('La NXP YA tiene homing: no hace falta repetirlo')
        elif bool(self.get_parameter('inicializar_al_arrancar').value):
            threading.Thread(target=self.inicializar_hilo, daemon=True).start()
        else:
            self.get_logger().warn('Brazo SIN homing. Para empezar: ros2 service call '
                                   '/cobot/inicializar std_srvs/srv/Trigger')

    def detectar_homing(self):
        """Si la NXP sigue con el homing hecho (solo se reinicio la NUC o este nodo), toma el
        cero de ahi: cero = posicion de salida (telemetria) - q (comando angulos)."""
        try:
            texto = ''
            for _ in range(3):              # la respuesta puede mezclarse con la del arranque
                ok, _ = self.operar('referencias', ('',), 5.0)
                texto = ' | '.join(self.lineas)
                if 'homing completo:' in texto:
                    break
                time.sleep(1.0)
            if 'homing completo: SI' not in texto or 'Cero: SI' not in texto:
                return False
            self.homing_nxp = True          # la NXP SI tiene homing: NO repetirlo
            t0 = time.monotonic()
            while not all(i in self.pos for i in EJE_ID) and time.monotonic() - t0 < 3.0:
                time.sleep(0.1)
            q = {}
            for _ in range(3):
                ok, _ = self.operar('angulos', ('',), 5.0)
                q = {}
                for linea in self.lineas:
                    for m in re.finditer(r'q([1-4])=(-?\d+)', linea):
                        q[int(m.group(1))] = int(m.group(2)) / 1000.0
                if len(q) == 4:
                    break
                time.sleep(1.0)
            if len(q) != 4 or not all(i in self.pos for i in EJE_ID):
                self.get_logger().warn('Homing en la NXP: SI, pero no pude leer los angulos')
                return False
            self.cero = [self.pos[EJE_ID[k]] - q[k + 1] for k in range(4)]
            self.homing_ok = True
            self.ultimo = 'Homing detectado al arrancar'
            return True
        except Exception as e:      # noqa: BLE001
            self.get_logger().warn('No se pudo revisar el homing: %s' % e)
            return False

    # ------------------------------------------------------------------ UART
    def escribir(self, datos: bytes):
        with self.lock_tx:
            self.ser.write(datos)

    def enviar(self, comando: str):
        self.escribir(trama(comando))

    def hilo_latido(self):
        while rclpy.ok():
            try:
                self.escribir(b'\r')        # una linea vacia: alimenta el watchdog, no hace nada
            except Exception:               # noqa: BLE001
                pass
            time.sleep(0.2)

    def hilo_lectura(self):
        buf = ''
        while rclpy.ok():
            try:
                datos = self.ser.read(256)
            except Exception as e:          # noqa: BLE001
                self.get_logger().error('Error leyendo la NXP: %s' % e)
                time.sleep(1.0)
                continue
            if not datos:
                continue
            buf += datos.decode('ascii', errors='replace')
            # El indicador "CAN[..]> " (sin salto de linea) marca que la NXP termino el comando.
            # Se cambia por una linea especial para procesarlo EN ORDEN: primero las lineas que
            # llegaron antes (la respuesta) y despues el aviso de "termino".
            buf = PROMPT.sub('\n' + MARCA_PROMPT + '\n', buf)
            while '\n' in buf:
                linea, buf = buf.split('\n', 1)
                linea = linea.strip()
                if linea == MARCA_PROMPT:
                    self.prompt.set()
                else:
                    self.procesar(linea)

    def procesar(self, linea: str):
        if not linea:
            return
        if linea.startswith('$') and '*' in linea:     # eco de nuestro propio comando
            return
        if linea.startswith('@E,'):
            for parte in linea[3:].split(';')[1:]:
                c = parte.split(',')
                if len(c) >= 2:
                    try:
                        self.pos[int(c[0])] = int(c[1]) / 1000.0
                    except ValueError:
                        pass
            self.publicar_articulaciones()
            return
        if linea.startswith('@CERO,'):
            try:
                self.cero = [int(v) / 1000.0 for v in linea[6:].split(',')[:4]]
            except ValueError:
                pass
            return
        if linea.startswith('@PINZA,'):
            try:
                self.pinza = int(linea[7:].split(',')[0])
            except ValueError:
                pass
            return
        if 'HOMING COMPLETADO' in linea:
            self.homing_ok = True
        elif 'HOMING NO POSIBLE' in linea or 'Referencia anterior descartada' in linea:
            self.homing_ok = False
        self.lineas.append(linea)
        self.get_logger().info('NXP: ' + linea)

    # ------------------------------------------------------------------ operaciones
    def operar(self, comando, ok_textos, timeout_s):
        """Manda un comando, espera el indicador de la NXP y decide por el texto que imprimio."""
        if not self.lock_op.acquire(blocking=False):
            return False, 'El brazo esta ocupado con otra operacion'
        try:
            self.ocupado = True
            self.lineas = []
            self.prompt.clear()
            self.enviar(comando)
            libre = '' in ok_textos
            fin = time.monotonic() + timeout_s
            t_prompt = None
            n_al_prompt = 0
            while True:
                # Decide la ULTIMA linea que diga exito o falla (comandos con respuesta conocida).
                if not libre:
                    for linea in reversed(self.lineas):
                        if any(f in linea for f in FALLAS):
                            return False, '%s: FALLO. %s' % (comando, ' | '.join(self.lineas[-6:]))
                        if any(o in linea for o in ok_textos):
                            return True, '%s: OK' % comando
                if self.prompt.is_set():
                    if libre:
                        return True, '%s: OK. %s' % (comando, ' | '.join(self.lineas[-6:]))
                    # El indicador llego sin el texto esperado: se sigue esperando mientras la
                    # NXP siga escribiendo (un homing tarda); si se calla 30 s, se da por perdido.
                    if t_prompt is None or len(self.lineas) != n_al_prompt:
                        t_prompt, n_al_prompt = time.monotonic(), len(self.lineas)
                        self.prompt.clear()
                    elif time.monotonic() - t_prompt > 30.0:
                        return False, '%s: respuesta no reconocida. %s' % (
                            comando, ' | '.join(self.lineas[-6:]))
                if time.monotonic() > fin:
                    return False, '%s: sin respuesta en %.0f s. %s' % (
                        comando, timeout_s, ' | '.join(self.lineas[-6:]))
                time.sleep(0.1)
        finally:
            self.ocupado = False
            self.lock_op.release()

    def secuencia(self, pasos):
        for comando, ok_textos, timeout_s in pasos:
            if self.paro_amr:
                self.ultimo = 'Paro del AMR activo: no se mueve el brazo'
                return False, self.ultimo
            ok, msg = self.operar(comando, ok_textos, timeout_s)
            self.ultimo = msg
            # rclpy no deja cambiar la severidad en la misma linea: una linea por severidad
            if ok:
                self.get_logger().info(msg)
            else:
                self.get_logger().error(msg)
            if not ok:
                return False, msg
            time.sleep(0.3)
        return True, self.ultimo

    def pasos_inicio(self):
        th = float(self.get_parameter('timeout_homing_s').value)
        tm = float(self.get_parameter('timeout_mover_s').value)
        return [('pinza cerrar', OK_PINZA, 5.0),
                ('homing todos', OK_HOMING, th),
                ('ir trabajo', OK_MOVER, tm)]

    def inicializar_hilo(self):
        time.sleep(1.0)
        ok, msg = self.secuencia(self.pasos_inicio())
        self.get_logger().info('INICIALIZACION %s: %s' % ('COMPLETA' if ok else 'FALLIDA', msg))

    # ------------------------------------------------------------------ servicios
    def responder(self, res, resultado):
        res.success, res.message = resultado
        return res

    def srv_inicializar(self, req, res):
        return self.responder(res, self.secuencia(self.pasos_inicio()))

    def srv_homing(self, req, res):
        th = float(self.get_parameter('timeout_homing_s').value)
        return self.responder(res, self.secuencia([('homing todos', OK_HOMING, th)]))

    def srv_trabajo(self, req, res):
        tm = float(self.get_parameter('timeout_mover_s').value)
        return self.responder(res, self.secuencia([('ir trabajo', OK_MOVER, tm)]))

    def srv_pinza_abrir(self, req, res):
        return self.responder(res, self.secuencia([('pinza abrir', OK_PINZA, 5.0)]))

    def srv_pinza_cerrar(self, req, res):
        return self.responder(res, self.secuencia([('pinza cerrar', OK_PINZA, 5.0)]))

    def srv_detener(self, req, res):
        self.escribir(b'!')
        self.ultimo = 'Detenido con ! (ejes sostenidos)'
        return self.responder(res, (True, self.ultimo))

    def srv_rearmar(self, req, res):
        if self.paro_amr:
            return self.responder(res, (False, 'Paro del AMR activo: primero liberarlo'))
        self.enviar('rearmar')
        self.ultimo = 'Rearme enviado a la NXP'
        return self.responder(res, (True, self.ultimo))

    # ------------------------------------------------------------------ entradas
    def cb_estop(self, msg):
        activo = bool(msg.data)
        if activo and not self.paro_amr:
            self.escribir(b'!')
            self.enviar('paro')
            self.get_logger().warn('Paro del AMR: brazo DETENIDO y paro enclavado en la NXP')
        self.paro_amr = activo

    def responder_cmd(self, texto, ok, lineas):
        import json
        self.pub_resp.publish(String(data=json.dumps(
            {'cmd': texto, 'ok': bool(ok), 'lineas': list(lineas)[-25:]})))

    def cb_cmd(self, msg):
        texto = msg.data.strip()
        if not re.fullmatch(r'[A-Za-z0-9 .\-]{1,60}', texto):
            self.get_logger().error('Comando de texto rechazado: %r' % texto)
            self.responder_cmd(texto, False, ['Comando de texto rechazado (caracteres)'])
            return
        if self.paro_amr:
            self.get_logger().error('Paro del AMR activo: comando ignorado')
            self.responder_cmd(texto, False, ['Paro del AMR activo'])
            return
        def hilo():
            ok, res = self.operar(texto, ('',), 300.0)
            lineas = list(self.lineas) if ok else [res]
            # Terminado, pero si la NXP imprimio una falla se reporta como problema.
            if ok and any(any(f in l for f in FALLAS) for l in lineas):
                ok = False
            self.ultimo = res
            if ok:
                self.get_logger().info('Comando de texto TERMINADO: %s' % res)
            else:
                self.get_logger().error('Comando de texto CON PROBLEMA: %s' % res)
            self.responder_cmd(texto, ok, lineas)
        threading.Thread(target=hilo, daemon=True).start()

    # ------------------------------------------------------------------ salidas
    def q_grados(self):
        if self.cero is None or not self.homing_ok:
            return None
        if not all(i in self.pos for i in EJE_ID):
            return None
        return [self.pos[EJE_ID[k]] - self.cero[k] for k in range(4)]

    def publicar_articulaciones(self):
        q = self.q_grados()
        if q is None:
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = NOMBRES
        js.position = [v * GRAD for v in q]
        self.pub_js.publish(js)

    def en_trabajo(self):
        q = self.q_grados()
        return q is not None and all(abs(q[k] - Q_TRABAJO[k]) <= TOL_TRABAJO for k in range(4))

    def publicar_estado(self):
        en_t = self.en_trabajo()
        self.pub_trabajo.publish(Bool(data=en_t))
        q = self.q_grados()
        qtxt = 'sin homing' if q is None else ' '.join('%.1f' % v for v in q)
        self.pub_estado.publish(String(data='homing=%s homing_nxp=%s en_trabajo=%s ocupado=%s pinza=%s '
                                            'paro_amr=%s q=[%s] ultimo=%s' % (
                                                self.homing_ok, self.homing_nxp or self.homing_ok,
                                                en_t, self.ocupado,
                                                                  self.pinza, self.paro_amr, qtxt,
                                                                  self.ultimo)))


def main():
    rclpy.init()
    nodo = BrazoNxp()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(nodo)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            nodo.escribir(b'!')       # al cerrar el nodo: congelar el brazo
        except Exception:             # noqa: BLE001
            pass
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
