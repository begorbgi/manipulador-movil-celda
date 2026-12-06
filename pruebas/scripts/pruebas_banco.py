#!/usr/bin/env python3
"""Pruebas en banco de Tlaloc (robot LEVANTADO, ruedas al aire).

Habla directo con la Tlaloc por MQTT (usuario 'nuc'); NO usa ROS 2.
Antes de correrlo: detener cmd_vel_bridge (dos publicadores = comandos mezclados).

Pruebas:
  watchdog  Mueve las ruedas y deja de mandar comandos (simula que se cae la NUC).
            Mide el tiempo desde el ultimo comando hasta que las ruedas se detienen.
  paro      Igual, pero manda un comando cero (paro normal). Sirve de referencia.
  seguimiento  Velocidad pedida vs. velocidad medida con los Omron (vx constante).
  latencia  Tiempo desde que la NUC manda movimiento hasta que la Tlaloc reporta
            motor_active=true en tlaloc/status (ida por MQTT + firmware + vuelta).
  estop     Mueve las ruedas; la persona presiona el paro. Mide desde que la Tlaloc
            reporta estop=true hasta que las ruedas se detienen.

Ejemplos:
  python3 pruebas_banco.py watchdog --vx 0.10 -n 10
  python3 pruebas_banco.py paro --vx 0.10 -n 10
  python3 pruebas_banco.py seguimiento --vx 0.05 0.10 0.15 0.20
  python3 pruebas_banco.py latencia -n 20
  python3 pruebas_banco.py estop -n 5

Resultados en ~/pruebas_banco/<prueba>_<fecha>/ : mensajes.csv, ensayos.csv, resumen.json
"""
import argparse
import csv
import json
import math
import os
import statistics
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import paho.mqtt.client as mqtt

HOST = os.environ.get('TLALOC_MQTT_HOST', '192.168.50.122')
PORT = 1883
RADIO_RUEDA_M = 0.20608 / 2.0          # mecanum.h
OMRON_CPR = 2000.0                     # 500 P/R x4, acoplados 1:1 a la rueda
PERIODO_CMD_S = 0.05                   # igual que cmd_vel_bridge (20 Hz)
VALID_MS = 300
VX_MAX_BANCO = 0.25                    # m/s, tope de seguridad del script


def credenciales():
    u = os.environ.get('TLALOC_MQTT_USER')
    p = os.environ.get('TLALOC_MQTT_PASS')
    if u and p:
        return u, p
    ruta = Path.home() / '.config' / 'tlaloc' / 'mqtt.env'
    vals = {}
    if ruta.is_file():
        for linea in ruta.read_text().splitlines():
            if '=' in linea and not linea.strip().startswith('#'):
                k, v = linea.split('=', 1)
                vals[k.strip()] = v.strip()
    u, p = u or vals.get('TLALOC_MQTT_USER'), p or vals.get('TLALOC_MQTT_PASS')
    if not u or not p:
        sys.exit(f'Faltan credenciales MQTT ({ruta})')
    return u, p


class Banco:
    def __init__(self, carpeta: Path):
        self.carpeta = carpeta
        self.lock = threading.Lock()
        self.enc = []           # (t_nuc, uptime_ms, [c0..c3])
        self.status = []        # (t_nuc, dict)
        self.cmd_log = []       # (t_nuc, vx, seq)
        self.vx = 0.0
        self.publicando = False
        self.seq = 0
        self.fin = False
        self.f_msg = open(carpeta / 'mensajes.csv', 'w', newline='')
        self.w_msg = csv.writer(self.f_msg)
        self.w_msg.writerow(['t_nuc_s', 'topico', 'payload'])

        self.cli = mqtt.Client()
        self.cli.username_pw_set(*credenciales())
        self.cli.on_message = self._on_msg
        self.cli.on_connect = lambda c, u, f, rc: c.subscribe(
            [('tlaloc/encoders', 0), ('tlaloc/status', 0)])
        self.cli.connect(HOST, PORT, 30)
        self.cli.loop_start()
        self.hilo = threading.Thread(target=self._publicador, daemon=True)
        self.hilo.start()

    # ---------- MQTT ----------
    def _on_msg(self, cli, ud, msg):
        t = time.monotonic()
        txt = msg.payload.decode(errors='replace')
        with self.lock:
            self.w_msg.writerow([f'{t:.4f}', msg.topic, txt])
            try:
                d = json.loads(txt)
            except ValueError:
                return
            if msg.topic == 'tlaloc/encoders':
                self.enc.append((t, int(d['uptime_ms']), [int(x) for x in d['counts']]))
            elif msg.topic == 'tlaloc/status':
                self.status.append((t, d))

    def _publicador(self):
        prox = time.monotonic()
        while not self.fin:
            if self.publicando:
                self.seq = (self.seq + 1) & 0xFFFFFFFF
                vx = self.vx
                p = json.dumps({'vx': vx, 'vy': 0.0, 'wz': 0.0, 'seq': self.seq,
                                'timestamp_ms': time.monotonic_ns() // 1_000_000,
                                'valid_ms': VALID_MS}, separators=(',', ':'))
                t = time.monotonic()
                self.cli.publish('tlaloc/cmd_vel', p, qos=0)
                with self.lock:
                    self.cmd_log.append((t, vx, self.seq))
                    self.w_msg.writerow([f'{t:.4f}', 'tlaloc/cmd_vel(tx)', p])
            prox += PERIODO_CMD_S
            time.sleep(max(0.0, prox - time.monotonic()))

    # ---------- ayudas ----------
    def ultimo_status(self):
        with self.lock:
            return self.status[-1][1] if self.status else None

    def esperar_status(self, t_max=5.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < t_max:
            if self.ultimo_status() is not None:
                return self.ultimo_status()
            time.sleep(0.05)
        return None

    def mandar(self, vx):
        self.vx = float(vx)
        self.publicando = True

    def callar(self):
        self.publicando = False

    def enc_desde(self, t0):
        with self.lock:
            return [e for e in self.enc if e[0] >= t0]

    def status_desde(self, t0):
        with self.lock:
            return [s for s in self.status if s[0] >= t0]

    def ultimo_cmd_t(self):
        with self.lock:
            return self.cmd_log[-1][0] if self.cmd_log else None

    def cerrar(self):
        self.callar()
        self.fin = True
        time.sleep(0.1)
        self.cli.loop_stop()
        self.cli.disconnect()
        self.f_msg.close()


def velocidades(muestras):
    """rad/s de cada rueda entre muestras consecutivas, con el reloj del MCU."""
    out = []
    for a, b in zip(muestras, muestras[1:]):
        dt = (b[1] - a[1]) / 1000.0
        if dt <= 0:
            continue
        w = [(cb - ca) / OMRON_CPR * 2 * math.pi / dt for ca, cb in zip(a[2], b[2])]
        out.append((b[0], w))
    return out


def instante_detenido(muestras, t_desde, n_quietas=2):
    """Primer t_nuc (>= t_desde) a partir del cual las 4 cuentas no cambian
    durante n_quietas muestras seguidas."""
    m = [e for e in muestras if e[0] >= t_desde]
    for i in range(len(m) - n_quietas):
        if all(m[i + k][2] == m[i][2] for k in range(1, n_quietas + 1)):
            return m[i][0]
    return None


def resumen(valores):
    v = [x for x in valores if x is not None]
    if not v:
        return {'n': 0}
    r = {'n': len(v), 'media': statistics.mean(v), 'min': min(v), 'max': max(v)}
    r['desv'] = statistics.stdev(v) if len(v) > 1 else 0.0
    return r


def verificar_listo(b: Banco):
    s = b.esperar_status()
    if s is None:
        sys.exit('No llega tlaloc/status. ¿Tlaloc conectada y broker activo?')
    problemas = []
    if s.get('estop'):
        problemas.append('paro de emergencia activo')
    if not s.get('batt_ok'):
        problemas.append('batt_ok=false')
    if s.get('motor_mode') != 'real':
        problemas.append('firmware en modo SIM')
    if problemas:
        sys.exit('No se puede iniciar: ' + ', '.join(problemas))
    with b.lock:
        n = len(b.enc)
    if n < 5:
        sys.exit('No llegan encoders (tlaloc/encoders).')


def rearmar(b: Banco, s=1.0):
    """El firmware exige un comando cero antes de aceptar movimiento."""
    b.mandar(0.0)
    time.sleep(s)


# ---------------- pruebas ----------------
def prueba_corte(b, args, modo):
    filas, tiempos = [], []
    for i in range(args.n):
        rearmar(b)
        b.mandar(args.vx)
        time.sleep(args.t_mov)
        if modo == 'watchdog':
            b.callar()
            t_corte = b.ultimo_cmd_t()
        else:
            b.mandar(0.0)
            t_corte = time.monotonic()
        time.sleep(args.t_obs)
        t_stop = instante_detenido(b.enc_desde(t_corte - 1.0), t_corte)
        dt = None if t_stop is None else t_stop - t_corte
        tiempos.append(dt)
        sts = [s for s in b.status_desde(t_corte) if s[1].get('motor_active') is False]
        dt_status = sts[0][0] - t_corte if sts else None
        filas.append({'ensayo': i + 1, 'vx_m_s': args.vx,
                      't_detencion_s': dt, 't_status_inactivo_s': dt_status})
        print(f'[{modo}] ensayo {i + 1}/{args.n}: ruedas quietas en '
              f'{dt if dt is None else round(dt, 3)} s')
    rearmar(b, 0.5)
    return filas, {'t_detencion_s': resumen(tiempos)}


def prueba_seguimiento(b, args):
    filas = []
    for vx in args.vx_lista:
        rearmar(b)
        b.mandar(vx)
        t0 = time.monotonic()
        time.sleep(args.t_mov)
        b.mandar(0.0)
        # descartar el arranque: usar solo la segunda mitad
        m = [e for e in b.enc_desde(t0 + args.t_mov / 2) if e[0] <= t0 + args.t_mov]
        v = velocidades(m)
        w_ref = vx / RADIO_RUEDA_M
        for k in range(4):
            ws = [x[1][k] for x in v]
            med = statistics.mean(ws) if ws else None
            err = None if med is None or w_ref == 0 else 100.0 * (med - w_ref) / w_ref
            filas.append({'vx_m_s': vx, 'rueda': k, 'w_ref_rad_s': w_ref,
                          'w_medida_rad_s': med,
                          'w_desv_rad_s': statistics.stdev(ws) if len(ws) > 1 else None,
                          'error_pct': err, 'muestras': len(ws)})
            print(f'[seguimiento] vx={vx:.2f} rueda {k}: ref={w_ref:.3f} '
                  f'medida={med if med is None else round(med, 3)} rad/s '
                  f'error={err if err is None else round(err, 1)} %')
        time.sleep(1.0)
    errs = [abs(f['error_pct']) for f in filas if f['error_pct'] is not None]
    return filas, {'error_abs_pct': resumen(errs)}


def prueba_latencia(b, args):
    filas, lat = [], []
    for i in range(args.n):
        rearmar(b, 1.5)
        t_ini = time.monotonic()
        b.mandar(args.vx)
        t_lim = t_ini + 2.0
        dt = None
        while time.monotonic() < t_lim:
            sts = [s for s in b.status_desde(t_ini) if s[1].get('motor_active') is True]
            if sts:
                dt = sts[0][0] - t_ini
                break
            time.sleep(0.005)
        b.mandar(0.0)
        lat.append(dt)
        filas.append({'ensayo': i + 1, 'latencia_s': dt})
        print(f'[latencia] ensayo {i + 1}/{args.n}: {dt if dt is None else round(dt * 1000, 1)} ms')
        time.sleep(0.5)
    return filas, {'latencia_s': resumen(lat)}


def prueba_estop(b, args):
    filas, tiempos = [], []
    for i in range(args.n):
        input(f'\n[estop] Ensayo {i + 1}/{args.n}: libera el paro y presiona Enter...')
        verificar_listo(b)
        rearmar(b)
        b.mandar(args.vx)
        t_ini = time.monotonic()
        print('Ruedas girando. PRESIONA EL PARO cuando quieras (tienes 20 s).')
        t_estop = None
        while time.monotonic() - t_ini < 20.0:
            sts = [s for s in b.status_desde(t_ini) if s[1].get('estop') is True]
            if sts:
                t_estop = sts[0][0]
                break
            time.sleep(0.01)
        if t_estop is None:
            b.mandar(0.0)
            print('No se detecto el paro; ensayo descartado.')
            filas.append({'ensayo': i + 1, 't_detencion_s': None})
            continue
        time.sleep(args.t_obs)
        b.mandar(0.0)
        t_stop = instante_detenido(b.enc_desde(t_estop - 1.0), t_estop)
        dt = None if t_stop is None else t_stop - t_estop
        tiempos.append(dt)
        filas.append({'ensayo': i + 1, 't_detencion_s': dt})
        print(f'[estop] ruedas quietas {dt if dt is None else round(dt, 3)} s '
              f'despues de recibir estop=true')
    return filas, {'t_detencion_s': resumen(tiempos)}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('prueba', choices=['watchdog', 'paro', 'seguimiento', 'latencia', 'estop'])
    ap.add_argument('-n', type=int, default=10, help='repeticiones')
    ap.add_argument('--vx', type=float, nargs='+', default=[0.10],
                    help='m/s (seguimiento acepta varias)')
    ap.add_argument('--t-mov', type=float, default=4.0, help='s girando antes de cortar')
    ap.add_argument('--t-obs', type=float, default=2.5, help='s observando despues del corte')
    args = ap.parse_args()
    if any(abs(v) > VX_MAX_BANCO for v in args.vx):
        sys.exit(f'vx limitado a ±{VX_MAX_BANCO} m/s en banco')
    args.vx_lista = args.vx
    args.vx = args.vx[0]

    carpeta = Path.home() / 'pruebas_banco' / f'{args.prueba}_{datetime.now():%Y%m%d_%H%M%S}'
    carpeta.mkdir(parents=True, exist_ok=True)
    print(f'Resultados en {carpeta}\nROBOT LEVANTADO. Ctrl+C detiene y manda cero.')
    b = Banco(carpeta)
    try:
        time.sleep(2.0)
        verificar_listo(b)
        if args.prueba in ('watchdog', 'paro'):
            filas, res = prueba_corte(b, args, args.prueba)
        elif args.prueba == 'seguimiento':
            filas, res = prueba_seguimiento(b, args)
        elif args.prueba == 'latencia':
            filas, res = prueba_latencia(b, args)
        else:
            filas, res = prueba_estop(b, args)
    except KeyboardInterrupt:
        print('\nInterrumpido: mandando cero.')
        b.mandar(0.0)
        time.sleep(0.5)
        b.cerrar()
        return
    b.mandar(0.0)
    time.sleep(0.5)
    b.cerrar()

    if filas:
        with open(carpeta / 'ensayos.csv', 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(filas[0].keys()))
            w.writeheader()
            w.writerows(filas)
    meta = {'prueba': args.prueba, 'vx': args.vx_lista, 'n': args.n,
            't_mov_s': args.t_mov, 't_obs_s': args.t_obs, 'valid_ms': VALID_MS,
            'periodo_cmd_s': PERIODO_CMD_S, 'resultados': res}
    (carpeta / 'resumen.json').write_text(json.dumps(meta, indent=2))
    print('\nRESUMEN:', json.dumps(res, indent=2))


if __name__ == '__main__':
    main()
