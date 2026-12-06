#!/usr/bin/env python3
"""optix_bridge: puente entre ROS (NUC del AMR Tlaloc) y FactoryTalk Optix por MQTT.

Formato Optix (fijo):  {"Timestamp": "...", "Records": [{"TagName": "...", "Value": ...}, ...]}

  amr/comando           Optix -> AMR   tags: Comando, Zona
  amr/estado            AMR -> Optix   cada 0.5 s (Conectado, Modo, ..., Ciclos, Respuesta)
  amr/pieza_entregada   AMR -> Optix   tag PiezaEntregada (numero de ciclo)

Comandos: INICIAR, DETENER, ARMAR, IR_A (+Zona), PIEZA_LISTA, MESA_LIBRE, ESTADO.

Rutina (una pieza por ciclo):
  ir a INICIO -> recoger pieza -> ir a UR3 -> (esperar MESA_LIBRE si la mesa esta ocupada)
  -> dejar pieza -> publicar PiezaEntregada -> regresar a INICIO -> esperar PIEZA_LISTA -> ...
  Bateria BAJA: termina la entrega en curso y se va a CARGA.
  Bateria CRITICA: deja de navegar a donde iba y se va a CARGA (no interrumpe el brazo a medias).
  Paro, falla del gate o perdida de localizacion: la rutina se DETIENE (hay que dar INICIAR).

Con usar_rutina:=true (default desde el 30-nov) INICIAR corre el CICLO REAL del nodo rutina
(/rutina/ciclo: RECOGER -> camara -> agarre -> UR3 -> dejar -> INICIO). Al terminar publica
PiezaEntregada y espera PIEZA_LISTA y MESA_LIBRE para el siguiente ciclo. El paso actual de la
rutina sale en el tag Paso y la correccion de la camara en CorreccionX/CorreccionY (mm).
DETENER llama /rutina/detener (cancela Nav2, desarma y congela el brazo).
La bateria solo se usa con usar_bateria:=true (la lectura del ADC de la Tlaloc esta pendiente).

Parametros ROS:
  navegacion_real (false): false = cada traslado se simula (el robot NO se mueve);
                           true  = usa Nav2 (accion navigate_to_pose) con las zonas de zonas_archivo.
  brazo_simulado  (true):  recoger/dejar pieza se simulan (el brazo aun no esta integrado).
  zonas_archivo   (~/mapas/zonas.yaml): coordenadas de INICIO, UR3 y CARGA en el marco map.
  t_sim_nav_s (6.0), t_sim_brazo_s (4.0): duracion de los pasos simulados.
Lo que siempre es real: el estado del AMR (modo, paro, bateria, pose...), armar/desarmar
el gate de seguridad y la comunicacion con Optix.

Seguridad:
  - Nunca publica velocidades distintas de cero (solo ceros para el arme y al detener).
  - Usa SOLO amr/... en el broker de Optix; no toca el broker interno (tlaloc/...).
  - Sin archivo de credenciales con permisos 600 no arranca.

Credenciales: ~/.config/tlaloc/optix.env (permisos 600):
  OPTIX_MQTT_HOST=10.43.63.241
  OPTIX_MQTT_PORT=1884
  OPTIX_MQTT_USER=amr
  OPTIX_MQTT_PASS=...
"""
import json
import math
import os
import stat
import time
from datetime import datetime, timezone
from pathlib import Path
from queue import Empty, Queue

import paho.mqtt.client as mqtt
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

T_CMD = 'amr/comando'
T_ESTADO = 'amr/estado'
T_PIEZA = 'amr/pieza_entregada'

PERIODO_ESTADO_S = 0.5
DATO_VIEJO_S = 1.5
DATO_LENTO_S = 3.0     # paro y bateria llegan a 1 Hz (tlaloc/status)
CEROS_TRAS_ARMAR = 5
CEROS_AL_DETENER = 5
MAX_PAYLOAD = 4096

ZONAS = ('INICIO', 'RECOGER', 'UR3', 'CARGA')


# ----------------------------------------------------------------------------- utilidades
def leer_credenciales():
    ruta = Path(os.environ.get('OPTIX_MQTT_CRED',
                               str(Path.home() / '.config' / 'tlaloc' / 'optix.env')))
    if not ruta.is_file():
        raise RuntimeError(f'No existe {ruta}: crea el archivo de credenciales de Optix')
    modo = stat.S_IMODE(ruta.stat().st_mode)
    if modo & 0o077:
        raise RuntimeError(f'{ruta} debe tener permisos 600 (ahora {oct(modo)}): chmod 600 {ruta}')
    valores = {}
    for linea in ruta.read_text(encoding='utf-8').splitlines():
        linea = linea.strip()
        if linea and not linea.startswith('#') and '=' in linea:
            k, v = linea.split('=', 1)
            valores[k.strip()] = v.strip()
    faltan = [k for k in ('OPTIX_MQTT_HOST', 'OPTIX_MQTT_PORT', 'OPTIX_MQTT_USER',
                          'OPTIX_MQTT_PASS') if not valores.get(k)]
    if faltan:
        raise RuntimeError(f'Faltan en {ruta}: {", ".join(faltan)}')
    return (valores['OPTIX_MQTT_HOST'], int(valores['OPTIX_MQTT_PORT']),
            valores['OPTIX_MQTT_USER'], valores['OPTIX_MQTT_PASS'])


def nuevo_cliente_mqtt(client_id):
    # Compatible con paho-mqtt 1.x y 2.x (callbacks estilo 1.x).
    try:
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, client_id=client_id)
    except AttributeError:
        return mqtt.Client(client_id=client_id)


def optix_payload(tags):
    return json.dumps({
        'Timestamp': datetime.now(timezone.utc).astimezone().isoformat(),
        'Records': [{'TagName': k, 'Value': v} for k, v in tags.items()],
    }, ensure_ascii=False)


def leer_optix(payload):
    """Devuelve {nombre_corto: valor} desde el formato Optix (o texto plano -> Comando)."""
    texto = payload.decode('utf-8', errors='replace').strip()
    try:
        datos = json.loads(texto)
    except json.JSONDecodeError:
        return {'Comando': texto}
    tags = {}
    if isinstance(datos, dict):
        for r in datos.get('Records', []):
            if isinstance(r, dict) and 'TagName' in r:
                nombre = str(r.get('TagName', '')).split('/')[-1]
                tags[nombre] = r.get('Value')
    elif isinstance(datos, str):
        tags['Comando'] = datos
    return tags


def leer_zonas(ruta):
    """Lee zonas.yaml -> {ZONA: (x, y, yaw_rad)}; las zonas con null se omiten."""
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


def yaw_de(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


# ----------------------------------------------------------------------------- nodo
class OptixBridge(Node):
    def __init__(self):
        super().__init__('optix_bridge')
        host, port, user, password = leer_credenciales()

        self.nav_real = bool(self.declare_parameter('navegacion_real', False).value)
        self.brazo_sim = bool(self.declare_parameter('brazo_simulado', True).value)
        self.t_sim_nav = float(self.declare_parameter('t_sim_nav_s', 6.0).value)
        self.t_sim_brazo = float(self.declare_parameter('t_sim_brazo_s', 4.0).value)
        self.usar_rutina = bool(self.declare_parameter('usar_rutina', True).value)
        self.usar_bateria = bool(self.declare_parameter('usar_bateria', False).value)
        self.ciclo_en_curso = False
        self.rutina_estado = {}
        self.create_subscription(String, '/rutina/estado', self.cb_rutina, 10)
        self.create_subscription(String, '/rutina/evento', self.cb_evento, 10)
        self.pieza_publicada = False
        self.cli_ciclo = self.create_client(Trigger, '/rutina/ciclo')
        self.cli_rutina_detener = self.create_client(Trigger, '/rutina/detener')
        ruta_zonas = str(self.declare_parameter('zonas_archivo', '~/mapas/zonas.yaml').value)
        self.zonas = leer_zonas(ruta_zonas)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.nav_id = 0              # cambia en cada meta nueva o cancelacion
        self.nav_goal = None         # goal handle de Nav2 en curso

        # Datos de ROS
        self.modo = None
        self.t_modo = None
        self.paro = None
        self.t_paro = None
        self.loc_ok = None
        self.t_loc = None
        self.habilitado = False
        self.bat_pct = None
        self.t_bat = None
        self.bat_nivel = None
        self.pose = None
        self.t_odom = None

        # Rutina
        self.rutina = 'DETENIDA'          # DETENIDA, EJECUTANDO, TERMINANDO, A_CARGA
        self.paso = 'NINGUNO'
        self.zona_actual = 'INICIO'       # se supone que arranca en INICIO
        self.destino = None
        self.fin_paso = None              # time.monotonic() en que termina el paso simulado
        self.con_pieza = False
        self.pieza_disponible = True      # la primera pieza ya esta en la mesa de INICIO
        self.mesa_libre = True            # al inicio la mesa del UR3 esta vacia
        self.ciclos = 0
        self.respuesta = 'NUC lista'

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.create_subscription(String, '/tlaloc/motion_state', self.cb_modo, 10)
        self.create_subscription(Bool, '/tlaloc/estop', self.cb_paro, 10)
        self.create_subscription(Bool, '/tlaloc/localization_valid', self.cb_loc, 10)
        self.create_subscription(Bool, '/tlaloc/motion_enabled', self.cb_habilitado, 10)
        self.create_subscription(BatteryState, '/tlaloc/battery', self.cb_bat, 10)
        self.create_subscription(String, '/tlaloc/battery_level', self.cb_bat_nivel, 10)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.cli_armar = self.create_client(Trigger, '/tlaloc/arm_motion')
        self.cli_desarmar = self.create_client(Trigger, '/tlaloc/disarm_motion')

        self.ceros_pendientes = 0
        self.al_armar = None              # accion pendiente cuando el arme responda
        self.tras_ceros = None            # accion que espera a que se manden los ceros del arme
        self.entrada = Queue()

        self.mqtt = nuevo_cliente_mqtt('NUC_AMR_TLALOC')
        self.mqtt.username_pw_set(user, password)
        self.mqtt.will_set(T_ESTADO, optix_payload({'Conectado': False}), qos=1, retain=True)
        self.mqtt.on_connect = self.on_connect
        self.mqtt.on_disconnect = self.on_disconnect
        self.mqtt.on_message = self.on_message
        self.mqtt.reconnect_delay_set(min_delay=1, max_delay=10)
        self.mqtt.connect_async(host, port, 30)
        self.mqtt.loop_start()

        self.create_timer(PERIODO_ESTADO_S, self.publicar_estado)
        self.create_timer(0.1, self.ciclo)
        sim = []
        if self.usar_rutina:
            sim.append('nada (INICIAR = rutina real)')
        elif not self.nav_real:
            sim.append('navegacion')
        if self.brazo_sim:
            sim.append('brazo')
        self.get_logger().info(f'optix_bridge iniciado: Optix en {host}:{port}. '
                               f'SIMULADO: {", ".join(sim) or "nada"}. '
                               f'Zonas con coordenadas: {", ".join(sorted(self.zonas)) or "ninguna"}')

    # ------------------------------------------------------------------ MQTT (hilo de paho)
    def on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            client.subscribe(T_CMD, qos=1)
            self.get_logger().info('Conectado al broker de Optix')
        else:
            self.get_logger().error(f'Optix rechazo la conexion: rc={rc}')

    def on_disconnect(self, client, userdata, rc):
        if rc != 0:
            self.get_logger().warn(f'Desconectado de Optix (rc={rc}); reintentando')

    def on_message(self, client, userdata, message):
        self.entrada.put(bytes(message.payload))

    # ------------------------------------------------------------------ ROS
    def cb_modo(self, msg):
        self.modo = msg.data
        self.t_modo = time.monotonic()

    def cb_paro(self, msg):
        self.paro = bool(msg.data)
        self.t_paro = time.monotonic()

    def cb_loc(self, msg):
        self.loc_ok = bool(msg.data)
        self.t_loc = time.monotonic()

    def cb_habilitado(self, msg):
        self.habilitado = bool(msg.data)

    def cb_bat(self, msg):
        self.bat_pct = round(msg.percentage * 100.0) if math.isfinite(msg.percentage) else None
        self.t_bat = time.monotonic()

    def cb_bat_nivel(self, msg):
        self.bat_nivel = msg.data

    def cb_evento(self, msg):
        # 1-dic: avisar a Optix en cuanto la pieza queda en la mesa del UR3, sin esperar a
        # que el AMR regrese a INICIO.
        if msg.data.strip() == 'PIEZA_ENTREGADA':
            self.ciclos += 1
            self.pieza_publicada = True
            self.mqtt.publish(T_PIEZA, optix_payload({'PiezaEntregada': self.ciclos}), qos=1)
            self.responder(f'Pieza entregada en el UR3 (ciclo {self.ciclos}); regresando a INICIO')

    def cb_rutina(self, msg):
        try:
            self.rutina_estado = json.loads(msg.data)
        except ValueError:
            pass

    def cb_odom(self, msg):
        p = msg.pose.pose
        self.pose = (round(p.position.x, 2), round(p.position.y, 2),
                     round(math.degrees(yaw_de(p.orientation)), 1))
        self.t_odom = time.monotonic()

    @staticmethod
    def fresco(t, limite=DATO_VIEJO_S):
        return t is not None and time.monotonic() - t <= limite

    # ------------------------------------------------------------------ salida a Optix
    def publicar_estado(self):
        modos = {'BLOCKED': 'BLOQUEADO', 'ARMED': 'ARMADO', 'FAULT': 'FALLA'}
        pose = self.pose if self.fresco(self.t_odom) else (0.0, 0.0, 0.0)
        zona = 'EN_CAMINO' if self.destino is not None else self.zona_actual
        if self.destino == 'INICIO' and self.zona_actual == 'UR3':
            zona = 'RETORNO'
        tags = {
            'Conectado': True,
            'Modo': modos.get(self.modo, 'DESCONOCIDO') if self.fresco(self.t_modo) else 'DESCONOCIDO',
            'EnMovimiento': bool(self.habilitado),
            'Paro': bool(self.paro) if self.fresco(self.t_paro, DATO_LENTO_S) else True,
            'LocalizacionOK': bool(self.loc_ok) if self.fresco(self.t_loc) else False,
            'BateriaPct': self.bat_pct if (self.bat_pct is not None and self.fresco(self.t_bat, DATO_LENTO_S)) else -1,
            'BateriaNivel': (self.bat_nivel or 'SIN_DATO') if self.usar_bateria else 'SIN_DATO',
            'X': pose[0],
            'Y': pose[1],
            'Yaw': pose[2],
            'ZonaActual': zona,
            'Rutina': self.rutina,
            'Paso': (self.rutina_estado.get('paso', self.paso) if self.ciclo_en_curso
                     else self.paso),
            'CorreccionX': (self.rutina_estado.get('correccion_mm') or [0, 0])[0],
            'CorreccionY': (self.rutina_estado.get('correccion_mm') or [0, 0])[1],
            'Ciclos': self.ciclos,
            'Respuesta': self.respuesta,
        }
        self.mqtt.publish(T_ESTADO, optix_payload(tags), qos=0, retain=True)

    def responder(self, texto):
        self.respuesta = texto
        self.get_logger().info(f'Respuesta: {texto}')
        self.publicar_estado()

    # ------------------------------------------------------------------ gate de seguridad
    def publicar_cero(self):
        self.cmd_pub.publish(Twist())

    def armar(self, despues=None):
        """Llama /tlaloc/arm_motion; si sale bien, manda ceros y ejecuta 'despues'."""
        if self.modo == 'ARMED' and self.fresco(self.t_modo):
            if despues:
                despues()
            return
        if not self.cli_armar.service_is_ready():
            self.responder('ARMAR: servicio no disponible (motion.launch no esta corriendo?)')
            return
        self.al_armar = despues
        fut = self.cli_armar.call_async(Trigger.Request())
        fut.add_done_callback(self.fin_armar)

    def fin_armar(self, fut):
        try:
            r = fut.result()
        except Exception as e:  # noqa: BLE001
            self.responder(f'ARMAR: error {e}')
            self.al_armar = None
            return
        if not r.success:
            self.responder(f'ARMAR: rechazado: {r.message}')
            self.al_armar = None
            return
        self.ceros_pendientes = max(self.ceros_pendientes, CEROS_TRAS_ARMAR)
        accion, self.al_armar = self.al_armar, None
        if accion:
            # El gate exige un CERO antes del primer movimiento: la accion (que puede mandar
            # una meta a Nav2) se ejecuta hasta que terminen de salir los ceros.
            self.tras_ceros = accion
        else:
            self.responder('ARMAR: OK')

    def desarmar(self):
        self.publicar_cero()
        self.ceros_pendientes = max(self.ceros_pendientes, CEROS_AL_DETENER)
        if self.cli_desarmar.service_is_ready():
            self.cli_desarmar.call_async(Trigger.Request())
        else:
            self.get_logger().warn('Servicio de desarme no disponible; solo se mandaron ceros')

    # ------------------------------------------------------------------ comandos de Optix
    def procesar(self, payload):
        if len(payload) > MAX_PAYLOAD:
            self.responder('Comando ignorado: mensaje demasiado grande')
            return
        tags = leer_optix(payload)
        self.get_logger().info("Llego de Optix (amr/comando): %s" % payload[:200].decode("utf-8", "replace"))   # 3-dic: depurar
        comando = str(tags.get('Comando', '') or '').strip().upper()
        zona = str(tags.get('Zona', '') or '').strip().upper()
        if not comando:
            return  # Optix puede publicar otros tags sin comando
        self.get_logger().info(f'Comando de Optix: {comando} {zona}')

        if comando == 'DETENER':
            self.detener('DETENER: OK, AMR detenido')
        elif comando == 'ARMAR':
            self.armar()
        elif comando == 'INICIAR':
            self.iniciar()
        elif comando == 'IR_A':
            self.ir_a(zona)
        elif comando == 'PIEZA_LISTA':
            self.pieza_disponible = True
            self.responder('PIEZA_LISTA: registrada')
        elif comando == 'MESA_LIBRE':
            self.mesa_libre = True
            self.responder('MESA_LIBRE: registrada')
        elif comando == 'ESTADO':
            self.responder('ESTADO: OK')
        else:
            self.responder(f'Comando desconocido: {comando}')

    def cancelar_nav(self):
        self.nav_id += 1
        if self.nav_goal is not None:
            self.nav_goal.cancel_goal_async()
            self.nav_goal = None

    def detener(self, texto):
        if self.usar_rutina and (self.ciclo_en_curso or self.rutina != 'DETENIDA'):
            if self.cli_rutina_detener.service_is_ready():
                self.cli_rutina_detener.call_async(Trigger.Request())
        self.cancelar_nav()
        self.rutina = 'DETENIDA'
        self.paso = 'NINGUNO'
        self.destino = None
        self.fin_paso = None
        self.al_armar = None
        self.tras_ceros = None
        self.desarmar()
        self.responder(texto)

    def iniciar(self):
        if self.rutina in ('EJECUTANDO', 'TERMINANDO', 'A_CARGA'):
            self.responder(f'INICIAR: ignorado, la rutina ya esta en {self.rutina}')
            return
        if self.usar_bateria and self.bat_nivel in ('BAJA', 'CRITICA'):
            self.responder(f'INICIAR: rechazado, bateria {self.bat_nivel}. Mandar a CARGA')
            return
        if self.usar_rutina:
            if self.ciclo_en_curso:
                self.responder('INICIAR: ignorado, ya hay un ciclo en curso')
                return
            if not self.cli_ciclo.service_is_ready():
                self.responder('INICIAR: rechazado, el nodo rutina no esta corriendo')
                return
            self.rutina = 'EJECUTANDO'
            self.pieza_disponible = True     # INICIAR = hay pieza y la mesa del UR3 esta libre
            self.mesa_libre = True
            self.responder('INICIAR: OK, ciclo real')
            self.lanzar_ciclo()
            return

        def arrancar():
            self.rutina = 'EJECUTANDO'
            self.responder('INICIAR: OK')
            self.siguiente_paso()
        self.armar(arrancar)

    def lanzar_ciclo(self):
        self.pieza_publicada = False
        self.ciclo_en_curso = True
        self.pieza_disponible = False
        self.mesa_libre = False
        self.paso = 'CICLO'
        fut = self.cli_ciclo.call_async(Trigger.Request())
        fut.add_done_callback(self.fin_ciclo)

    def fin_ciclo(self, fut):
        self.ciclo_en_curso = False
        try:
            r = fut.result()
        except Exception as e:  # noqa: BLE001
            r = None
            texto = f'Ciclo con error: {e}'
        if r is not None and r.success:
            self.zona_actual = 'INICIO'
            if not self.pieza_publicada:          # por si el evento no llego
                self.ciclos += 1
                self.mqtt.publish(T_PIEZA, optix_payload({'PiezaEntregada': self.ciclos}), qos=1)
            self.pieza_publicada = False
            self.responder(f'Ciclo {self.ciclos} completo: AMR en INICIO')
            if self.rutina == 'EJECUTANDO':
                self.paso = 'ESPERANDO_PIEZA'
            else:
                self.paso = 'NINGUNO'
            return
        if r is not None:
            texto = r.message
        self.rutina = 'DETENIDA'
        self.paso = 'FALLA'
        self.responder(texto[:200])

    def ir_a(self, zona):
        if zona not in ZONAS:
            self.responder(f'IR_A: zona invalida "{zona}" (usar INICIO, UR3 o CARGA)')
            return
        if self.rutina in ('EJECUTANDO', 'TERMINANDO'):
            self.responder('IR_A: rechazado, hay una rutina en curso (mandar DETENER primero)')
            return

        if self.nav_real and zona not in self.zonas:
            self.responder(f'IR_A {zona}: rechazado, la zona no tiene coordenadas en zonas.yaml')
            return

        def ir():
            self.rutina = 'A_CARGA' if zona == 'CARGA' else 'DETENIDA'
            self.navegar(zona, 'YENDO_A_CARGA' if zona == 'CARGA' else f'YENDO_A_{zona}')
            if self.destino == zona:
                self.responder(f'IR_A {zona}: OK')
        self.armar(ir)

    # ------------------------------------------------------------------ pasos (simulados)
    def navegar(self, zona, paso):
        self.destino = zona
        self.paso = paso
        if not self.nav_real:
            self.fin_paso = time.monotonic() + self.t_sim_nav
            return
        self.fin_paso = None
        if zona not in self.zonas:
            self.detener(f'{zona}: sin coordenadas en zonas.yaml')
            return
        if not self.nav.server_is_ready():
            self.detener('Nav2 no disponible (navegacion.launch no esta corriendo?)')
            return
        x, y, yaw = self.zonas[zona]
        meta = NavigateToPose.Goal()
        meta.pose.header.frame_id = 'map'
        meta.pose.header.stamp = self.get_clock().now().to_msg()
        meta.pose.pose.position.x = x
        meta.pose.pose.position.y = y
        meta.pose.pose.orientation.z = math.sin(yaw / 2.0)
        meta.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.cancelar_nav()
        mi_id = self.nav_id
        self.get_logger().info(f'Nav2 -> {zona} ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} grados)')
        fut = self.nav.send_goal_async(meta)
        fut.add_done_callback(lambda f: self.nav_aceptada(f, mi_id, zona))

    def nav_aceptada(self, fut, mi_id, zona):
        if mi_id != self.nav_id:
            return
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.detener(f'Nav2 rechazo la meta {zona}')
            return
        self.nav_goal = gh
        gh.get_result_async().add_done_callback(lambda f: self.nav_terminada(f, mi_id, zona))

    def nav_terminada(self, fut, mi_id, zona):
        if mi_id != self.nav_id:
            return                      # meta vieja o cancelada a proposito
        self.nav_goal = None
        estado = fut.result().status
        if estado == GoalStatus.STATUS_SUCCEEDED:
            self.terminar_paso()
        else:
            self.detener(f'Nav2 no pudo llegar a {zona} (estado {estado})')

    def brazo(self, paso):
        self.paso = paso
        self.fin_paso = time.monotonic() + self.t_sim_brazo  # TODO: servicios del cobot

    def siguiente_paso(self):
        """Decide el siguiente paso de la rutina segun la situacion actual."""
        if self.rutina == 'A_CARGA':
            if self.zona_actual == 'CARGA':
                self.rutina = 'DETENIDA'
                self.paso = 'EN_CARGA'
                self.desarmar()
                self.responder('Llego a CARGA')
            else:
                self.navegar('CARGA', 'YENDO_A_CARGA')
            return
        if self.rutina not in ('EJECUTANDO', 'TERMINANDO'):
            return

        if self.con_pieza:
            if self.zona_actual != 'UR3':
                self.navegar('UR3', 'YENDO_A_UR3')
            elif self.mesa_libre:
                self.brazo('DEJANDO_PIEZA')
            else:
                self.paso = 'ESPERANDO_MESA'
            return

        # Sin pieza
        if self.rutina == 'TERMINANDO':
            self.rutina = 'A_CARGA'
            self.responder('Bateria BAJA: entrega terminada, va a CARGA')
            self.siguiente_paso()
            return
        if self.zona_actual != 'INICIO':
            self.navegar('INICIO', 'REGRESANDO_A_INICIO')
        elif self.pieza_disponible:
            self.brazo('RECOGIENDO_PIEZA')
        else:
            self.paso = 'ESPERANDO_PIEZA'

    def terminar_paso(self):
        """Se llama cuando el paso simulado en curso termina."""
        self.fin_paso = None
        if self.destino is not None:
            self.zona_actual = self.destino
            self.destino = None
            if self.rutina == 'DETENIDA':          # fue un IR_A manual
                self.paso = f'EN_{self.zona_actual}'
                self.desarmar()
                self.responder(f'Llego a {self.zona_actual}')
                return
        elif self.paso == 'RECOGIENDO_PIEZA':
            self.con_pieza = True
            self.pieza_disponible = False
        elif self.paso == 'DEJANDO_PIEZA':
            self.con_pieza = False
            self.mesa_libre = False
            self.ciclos += 1
            self.mqtt.publish(T_PIEZA, optix_payload({'PiezaEntregada': self.ciclos}), qos=1)
            self.responder(f'Pieza entregada (ciclo {self.ciclos})')
        self.siguiente_paso()

    # ------------------------------------------------------------------ ciclo principal
    def ciclo(self):
        if self.ceros_pendientes > 0:
            self.publicar_cero()
            self.ceros_pendientes -= 1
        elif self.tras_ceros is not None:
            accion, self.tras_ceros = self.tras_ceros, None
            accion()

        while True:
            try:
                payload = self.entrada.get_nowait()
            except Empty:
                break
            self.procesar(payload)

        activa = self.rutina != 'DETENIDA' or self.destino is not None
        if activa:
            # Seguridad: paro, falla del gate o localizacion invalida -> detener.
            if self.paro is True or not self.fresco(self.t_paro, DATO_LENTO_S):
                self.detener('Rutina DETENIDA: paro de emergencia (o sin estado del paro)')
                return
            if self.modo == 'FAULT':
                self.detener('Rutina DETENIDA: falla del gate de seguridad')
                return
            if self.loc_ok is False or not self.fresco(self.t_loc):
                self.detener('Rutina DETENIDA: localizacion invalida')
                return
            # Bateria
            if not self.usar_bateria:
                pass
            elif self.bat_nivel == 'CRITICA' and self.rutina in ('EJECUTANDO', 'TERMINANDO'):
                self.rutina = 'A_CARGA'
                self.responder('Bateria CRITICA: va a CARGA')
                if self.destino is not None:       # deja de ir a donde iba
                    self.cancelar_nav()
                    self.destino = None
                    self.fin_paso = None
                    self.zona_actual = 'EN_CAMINO'
                if self.fin_paso is None:          # si el brazo trabaja, se espera a que termine
                    self.siguiente_paso()
            elif self.bat_nivel == 'BAJA' and self.rutina == 'EJECUTANDO':
                self.rutina = 'TERMINANDO'
                self.responder('Bateria BAJA: termina la entrega y va a CARGA')

        if self.usar_rutina and self.rutina == 'EJECUTANDO' and not self.ciclo_en_curso:
            if not self.pieza_disponible:
                self.paso = 'ESPERANDO_PIEZA'
            elif not self.mesa_libre:
                self.paso = 'ESPERANDO_MESA'
            else:
                self.lanzar_ciclo()
            return
        if self.fin_paso is not None and time.monotonic() >= self.fin_paso:
            self.terminar_paso()
        elif self.fin_paso is None and self.paso in ('ESPERANDO_MESA', 'ESPERANDO_PIEZA'):
            self.siguiente_paso()

    def destroy_node(self):
        try:
            self.mqtt.publish(T_ESTADO, optix_payload({'Conectado': False}), qos=1, retain=True)
            self.mqtt.loop_stop()
            self.mqtt.disconnect()
        finally:
            super().destroy_node()


def main():
    rclpy.init()
    nodo = OptixBridge()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
