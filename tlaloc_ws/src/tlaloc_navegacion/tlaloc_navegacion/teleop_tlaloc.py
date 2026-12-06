#!/usr/bin/env python3
"""Teleoperacion por teclado del AMR Tlaloc (estilo TurtleBot, con movimiento lateral).

Publica en /cmd_vel_nav a 10 Hz SIEMPRE (aunque no presiones nada), asi el gate de
seguridad no marca timeout. Si este programa se cierra o se traba, deja de publicar y el
gate + el firmware detienen el robot solos.

Teclas (cada pulsacion SUMA un paso; el robot mantiene esa velocidad):
   w / x : adelante / atras        (paso 0.10 m/s, max 0.30)
   a / d : lateral izquierda / derecha (paso 0.10 m/s, max 0.30)
   q / e : girar izquierda / derecha   (paso 0.10 rad/s, max 0.50)
   s o espacio : ALTO (todo a cero)
   r     : rearmar (despues de un paro o FAULT)
   Ctrl+C: salir (manda cero)
"""
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

PASO_LIN = 0.10
PASO_ROT = 0.10
MAX_LIN = 0.30
MAX_ROT = 0.50


def limitar(v, m):
    return max(-m, min(m, round(v, 3)))


class Teleop(Node):
    def __init__(self):
        super().__init__('teleop_tlaloc')
        self.pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.cli = self.create_client(Trigger, '/tlaloc/arm_motion')
        self.estado = '?'
        self.create_subscription(String, '/tlaloc/motion_state', self.cb_estado, 10)
        self.vx = self.vy = self.wz = 0.0

    def cb_estado(self, msg):
        self.estado = msg.data

    def publicar(self):
        t = Twist()
        t.linear.x = self.vx
        t.linear.y = self.vy
        t.angular.z = self.wz
        self.pub.publish(t)

    def alto(self):
        self.vx = self.vy = self.wz = 0.0

    def armar(self):
        self.alto()
        self.publicar()   # cero inmediato antes de esperar al servicio
        if not self.cli.wait_for_service(timeout_sec=2.0):
            return 'servicio /tlaloc/arm_motion no disponible (corre motion.launch.py?)'
        fut = self.cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        if fut.result() is None:
            return 'sin respuesta del arme'
        r = fut.result()
        return ('ARMADO' if r.success else 'NO ARMADO') + ': ' + r.message


def leer_tecla(timeout):
    r, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if r else None


def main():
    rclpy.init()
    n = Teleop()
    viejo = termios.tcgetattr(sys.stdin)
    print(__doc__)
    print(n.armar())
    try:
        tty.setcbreak(sys.stdin.fileno())
        ultimo = 0.0
        while rclpy.ok():
            k = leer_tecla(0.1)
            if k is not None:
                k = k.lower()
                if k == 'w':
                    n.vx = limitar(n.vx + PASO_LIN, MAX_LIN)
                elif k == 'x':
                    n.vx = limitar(n.vx - PASO_LIN, MAX_LIN)
                elif k == 'a':
                    n.vy = limitar(n.vy + PASO_LIN, MAX_LIN)
                elif k == 'd':
                    n.vy = limitar(n.vy - PASO_LIN, MAX_LIN)
                elif k == 'q':
                    n.wz = limitar(n.wz + PASO_ROT, MAX_ROT)
                elif k == 'e':
                    n.wz = limitar(n.wz - PASO_ROT, MAX_ROT)
                elif k in ('s', ' '):
                    n.alto()
                elif k == 'r':
                    print('\r\n' + n.armar())
            n.publicar()
            rclpy.spin_once(n, timeout_sec=0.0)
            if time.monotonic() - ultimo > 0.5 or k is not None:
                ultimo = time.monotonic()
                sys.stdout.write(f'\r[{n.estado:8s}] adelante={n.vx:+.2f} m/s  '
                                 f'lateral={n.vy:+.2f} m/s  giro={n.wz:+.2f} rad/s   ')
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        n.alto()
        for _ in range(5):
            n.publicar()
            time.sleep(0.05)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, viejo)
        print('\nTeleop cerrado: velocidad en cero.')
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
