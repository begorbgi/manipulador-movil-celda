"""battery_monitor: voltaje de la bateria (INA226 en la Tlaloc) -> ROS 2.

Lee /tlaloc/status (JSON que publica status_bridge) y usa los campos del firmware v23:
    "batt_ok": true/false     "batt_mV": 24310

Publica:
    /tlaloc/battery         sensor_msgs/BatteryState (voltaje y porcentaje aproximado;
                            sirve para el nodo IsBatteryLow del arbol de Nav2)
    /tlaloc/battery_level   std_msgs/String: OK | BAJA | CRITICA | SIN_DATO

Niveles (LiPo 6S, parametros):
    BAJA     < 21.0 V  (3.50 V/celda) -> avisar e ir a cargar
    CRITICA  < 19.8 V  (3.30 V/celda) -> detenerse
Para entrar a un nivel peor hacen falta varias lecturas seguidas (el voltaje cae
cuando aceleran los motores). Para regresar a un nivel mejor hay que superar el umbral
mas una histeresis. Sin datos frescos -> SIN_DATO.
"""
import json
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

ORDEN = {"OK": 0, "BAJA": 1, "CRITICA": 2}


def porcentaje_lipo(v_celda):
    """Porcentaje aproximado de una celda LiPo en reposo (curva tipica)."""
    tabla = [(3.30, 0.0), (3.50, 5.0), (3.68, 20.0), (3.75, 40.0),
             (3.82, 60.0), (3.95, 80.0), (4.10, 95.0), (4.20, 100.0)]
    if v_celda <= tabla[0][0]:
        return 0.0
    for (v0, p0), (v1, p1) in zip(tabla, tabla[1:]):
        if v_celda <= v1:
            return p0 + (p1 - p0) * (v_celda - v0) / (v1 - v0)
    return 100.0


class BatteryMonitor(Node):
    def __init__(self):
        super().__init__("battery_monitor")
        self.declare_parameter("celdas", 6)
        self.declare_parameter("v_baja", 21.0)
        self.declare_parameter("v_critica", 19.8)
        self.declare_parameter("histeresis", 0.3)
        self.declare_parameter("lecturas_para_bajar", 5)
        self.declare_parameter("timeout_s", 3.0)

        self.celdas = int(self.get_parameter("celdas").value)
        self.v_baja = float(self.get_parameter("v_baja").value)
        self.v_critica = float(self.get_parameter("v_critica").value)
        self.hist = float(self.get_parameter("histeresis").value)
        self.n_bajar = int(self.get_parameter("lecturas_para_bajar").value)
        self.timeout = float(self.get_parameter("timeout_s").value)

        self.voltaje = None
        self.t_dato = 0.0
        self.nivel = "SIN_DATO"
        self.candidato = None
        self.cuenta = 0

        self.pub_bat = self.create_publisher(BatteryState, "/tlaloc/battery", 10)
        self.pub_nivel = self.create_publisher(String, "/tlaloc/battery_level", 10)
        self.create_subscription(String, "/tlaloc/status", self.cb_status, 10)
        self.create_timer(1.0, self.publicar)
        self.get_logger().info(
            "Monitor de bateria %dS: BAJA < %.1f V, CRITICA < %.1f V"
            % (self.celdas, self.v_baja, self.v_critica))

    # ------------------------------------------------------------------
    def cb_status(self, msg):
        try:
            d = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        if d.get("batt_ok") is True and isinstance(d.get("batt_mV"), (int, float)) and d["batt_mV"] > 0:
            self.voltaje = d["batt_mV"] / 1000.0
            self.t_dato = time.monotonic()
            self.evaluar(self.voltaje)

    def nivel_por_voltaje(self, v):
        """Nivel que corresponde a v, con histeresis para mejorar."""
        if self.nivel == "CRITICA":
            if v < self.v_critica + self.hist:
                return "CRITICA"
            return "BAJA" if v < self.v_baja + self.hist else "OK"
        if self.nivel == "BAJA":
            if v < self.v_critica:
                return "CRITICA"
            return "BAJA" if v < self.v_baja + self.hist else "OK"
        if v < self.v_critica:
            return "CRITICA"
        if v < self.v_baja:
            return "BAJA"
        return "OK"

    def evaluar(self, v):
        nuevo = self.nivel_por_voltaje(v)
        if self.nivel == "SIN_DATO":
            self.cambiar(nuevo, v)
            return
        if nuevo == self.nivel:
            self.candidato, self.cuenta = None, 0
            return
        if ORDEN[nuevo] < ORDEN[self.nivel]:          # mejora: inmediato (ya hay histeresis)
            self.cambiar(nuevo, v)
            return
        if nuevo != self.candidato:                    # empeora: varias lecturas seguidas
            self.candidato, self.cuenta = nuevo, 0
        self.cuenta += 1
        if self.cuenta >= self.n_bajar:
            self.cambiar(nuevo, v)

    def cambiar(self, nivel, v):
        anterior = self.nivel
        self.nivel = nivel
        self.candidato, self.cuenta = None, 0
        texto = "Bateria %s: %.2f V (%.2f V/celda) [antes %s]" % (nivel, v, v / self.celdas, anterior)
        if nivel == "CRITICA":
            self.get_logger().error(texto + " -> DETENERSE")
        elif nivel == "BAJA":
            self.get_logger().warn(texto + " -> ir a cargar")
        else:
            self.get_logger().info(texto)
        self.publicar()

    # ------------------------------------------------------------------
    def publicar(self):
        if self.voltaje is not None and time.monotonic() - self.t_dato > self.timeout:
            if self.nivel != "SIN_DATO":
                self.get_logger().warn("Bateria SIN_DATO: no llega voltaje desde hace %.0f s" % self.timeout)
            self.nivel = "SIN_DATO"
            self.voltaje = None
            self.candidato, self.cuenta = None, 0

        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        b.design_capacity = 6.0
        b.current = float("nan")
        b.charge = float("nan")
        b.capacity = float("nan")
        b.temperature = float("nan")
        if self.voltaje is None:
            b.present = False
            b.voltage = float("nan")
            b.percentage = float("nan")
            b.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        else:
            b.present = True
            b.voltage = float(self.voltaje)
            b.percentage = porcentaje_lipo(self.voltaje / self.celdas) / 100.0
            b.power_supply_health = (BatteryState.POWER_SUPPLY_HEALTH_DEAD if self.nivel == "CRITICA"
                                     else BatteryState.POWER_SUPPLY_HEALTH_GOOD)
        self.pub_bat.publish(b)
        s = String()
        s.data = self.nivel
        self.pub_nivel.publish(s)


def main(args=None):
    rclpy.init(args=args)
    nodo = BatteryMonitor()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
