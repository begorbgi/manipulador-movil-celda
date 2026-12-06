#!/usr/bin/env python3
"""Pruebas en el PISO: odometria de ruedas vs. EKF vs. medicion real.

Requiere corriendo:  ros2 launch tlaloc_bringup motion.launch.py
(sensores + odometria + EKF + supervisor + motion_safety_gate + cmd_vel_bridge)

El movimiento pasa por el motion_safety_gate (/cmd_vel_nav), asi que respeta el paro,
la localizacion valida y los timeouts. El script arma el gate, manda cero, se mueve
un tiempo fijo, manda cero y desarma.

  python3 pruebas_piso.py recto -n 5 --v 0.10 --d 1.0     # avanzar ~1 m
  python3 pruebas_piso.py lateral -n 5 --v 0.10 --d 1.0   # mecanum: de lado ~1 m
  python3 pruebas_piso.py giro -n 5 --w 0.30 --vueltas 1  # ~360 grados

En cada ensayo: pon el robot sobre la marca, Enter, espera, y escribe lo que mediste
con cinta / transportador. Resultados en ~/pruebas_piso/<prueba>_<fecha>.csv
"""
import argparse
import csv
import math
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger


def yaw_de(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Pista:
    """Pose acumulada de un topico de odometria, con yaw desenrollado."""

    def __init__(self):
        self.lock = threading.Lock()
        self.x = self.y = None
        self.yaw_crudo = None
        self.yaw_acum = 0.0
        self.n = 0

    def cb(self, msg):
        p = msg.pose.pose.position
        y = yaw_de(msg.pose.pose.orientation)
        with self.lock:
            if self.yaw_crudo is not None:
                d = y - self.yaw_crudo
                d = math.atan2(math.sin(d), math.cos(d))
                self.yaw_acum += d
            self.yaw_crudo = y
            self.x, self.y = p.x, p.y
            self.n += 1

    def foto(self):
        with self.lock:
            return (self.x, self.y, self.yaw_acum, self.n, self.yaw_crudo)


class Piso(Node):
    def __init__(self):
        super().__init__('pruebas_piso')
        self.ekf = Pista()
        self.ruedas = Pista()
        self.create_subscription(Odometry, '/odom', self.ekf.cb, 20)
        self.create_subscription(Odometry, '/tlaloc/wheel/odom_raw', self.ruedas.cb, 20)
        self.pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.cli_arm = self.create_client(Trigger, '/tlaloc/arm_motion')
        self.cli_disarm = self.create_client(Trigger, '/tlaloc/disarm_motion')

    def llamar(self, cli, nombre):
        if not cli.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f'No existe el servicio {nombre}')
        fut = cli.call_async(Trigger.Request())
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 3.0:
            time.sleep(0.02)
        if not fut.done():
            raise RuntimeError(f'{nombre} no respondio')
        return fut.result()

    def mandar(self, vx, vy, wz, segundos):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(wz)
        fin = time.monotonic() + segundos
        while time.monotonic() < fin:
            self.pub.publish(msg)
            time.sleep(0.05)


def delta(a, b):
    """Desplazamiento y giro entre dos fotos, expresado en el marco inicial del robot."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    c, s = math.cos(-a[4]), math.sin(-a[4])
    return dx * c - dy * s, dx * s + dy * c, math.degrees(b[2] - a[2])


def pedir_float(texto):
    while True:
        r = input(texto).strip().replace(',', '.')
        if r == '':
            return None
        try:
            return float(r)
        except ValueError:
            print('Escribe un numero (o Enter para dejarlo vacio).')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('prueba', choices=['recto', 'lateral', 'giro'])
    ap.add_argument('-n', type=int, default=5)
    ap.add_argument('--v', type=float, default=0.10, help='m/s (recto/lateral)')
    ap.add_argument('--d', type=float, default=1.0, help='m nominales (recto/lateral)')
    ap.add_argument('--w', type=float, default=0.30, help='rad/s (giro)')
    ap.add_argument('--vueltas', type=float, default=1.0)
    a = ap.parse_args()
    if a.v > 0.25 or a.w > 0.6:
        sys.exit('Limites de prueba: v <= 0.25 m/s, w <= 0.6 rad/s')

    rclpy.init()
    nodo = Piso()
    ex = MultiThreadedExecutor()
    ex.add_node(nodo)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(1.5)
    if nodo.ekf.foto()[3] == 0 or nodo.ruedas.foto()[3] == 0:
        sys.exit('No llegan /odom o /tlaloc/wheel/odom_raw. ¿Esta corriendo motion.launch.py?')

    if a.prueba == 'giro':
        vx, vy, wz = 0.0, 0.0, a.w
        dur = a.vueltas * 2 * math.pi / a.w
        nominal = f'{360 * a.vueltas:.0f} grados'
    else:
        vx, vy, wz = (a.v, 0.0, 0.0) if a.prueba == 'recto' else (0.0, a.v, 0.0)
        dur = a.d / a.v
        nominal = f'{a.d:.2f} m'

    carpeta = Path.home() / 'pruebas_piso'
    carpeta.mkdir(exist_ok=True)
    ruta = carpeta / f'{a.prueba}_{datetime.now():%Y%m%d_%H%M%S}.csv'
    campos = ['ensayo', 'prueba', 'v_cmd', 'w_cmd', 'duracion_s',
              'ruedas_avance_m', 'ruedas_lateral_m', 'ruedas_giro_deg',
              'ekf_avance_m', 'ekf_lateral_m', 'ekf_giro_deg',
              'real_avance_m', 'real_lateral_m', 'real_giro_deg']
    f = open(ruta, 'w', newline='')
    w = csv.DictWriter(f, fieldnames=campos)
    w.writeheader()

    print(f'\nPrueba "{a.prueba}" ({nominal} nominal, {dur:.1f} s). Resultados: {ruta}')
    print('Ctrl+C en cualquier momento manda cero y desarma.\n')
    try:
        for i in range(1, a.n + 1):
            input(f'Ensayo {i}/{a.n}: coloca el robot sobre la marca, libera el paro y presiona Enter...')
            r = nodo.llamar(nodo.cli_arm, '/tlaloc/arm_motion')
            if not r.success:
                print('No se pudo armar:', r.message)
                continue
            nodo.mandar(0, 0, 0, 1.0)              # el gate exige un cero tras armar
            e0, r0 = nodo.ekf.foto(), nodo.ruedas.foto()
            nodo.mandar(vx, vy, wz, dur)
            nodo.mandar(0, 0, 0, 1.0)
            nodo.llamar(nodo.cli_disarm, '/tlaloc/disarm_motion')
            time.sleep(1.0)
            e1, r1 = nodo.ekf.foto(), nodo.ruedas.foto()
            de, dr = delta(e0, e1), delta(r0, r1)
            print(f'  Ruedas: avance {dr[0]:.3f} m, lateral {dr[1]:.3f} m, giro {dr[2]:.1f} deg')
            print(f'  EKF   : avance {de[0]:.3f} m, lateral {de[1]:.3f} m, giro {de[2]:.1f} deg')
            print('  Medicion real (Enter si no la mediste):')
            ra = pedir_float('    avance real [m] (hacia el frente inicial): ')
            rl = pedir_float('    lateral real [m] (+ a la izquierda): ')
            rg = pedir_float('    giro real [deg] (+ antihorario; una vuelta = 360): ')
            w.writerow({'ensayo': i, 'prueba': a.prueba, 'v_cmd': a.v if a.prueba != 'giro' else 0,
                        'w_cmd': a.w if a.prueba == 'giro' else 0, 'duracion_s': round(dur, 2),
                        'ruedas_avance_m': round(dr[0], 4), 'ruedas_lateral_m': round(dr[1], 4),
                        'ruedas_giro_deg': round(dr[2], 2),
                        'ekf_avance_m': round(de[0], 4), 'ekf_lateral_m': round(de[1], 4),
                        'ekf_giro_deg': round(de[2], 2),
                        'real_avance_m': ra, 'real_lateral_m': rl, 'real_giro_deg': rg})
            f.flush()
    except KeyboardInterrupt:
        print('\nInterrumpido.')
    finally:
        nodo.mandar(0, 0, 0, 0.5)
        try:
            nodo.llamar(nodo.cli_disarm, '/tlaloc/disarm_motion')
        except Exception:
            pass
        f.close()
        print(f'Guardado en {ruta}')
        rclpy.shutdown()


if __name__ == '__main__':
    main()
