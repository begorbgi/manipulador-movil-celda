#!/usr/bin/env python3
"""Evaluacion del detector de personas (MobileNet-SSD en el NCS) para monitoreo de la celda.

Corre con la camara (hw03_camera), el worker OpenVINO y hw03_inference ya activos.
Graba cada mensaje de /camera/detections durante una sesion con una etiqueta:

  vacia      la celda SIN personas (todo lo que vea la camara cuenta como falso positivo)
  persona_*  una persona SIEMPRE visible (cada imagen sin deteccion es un falso negativo)

Ejemplos:
  python3 evaluar_personas.py vacia --s 180
  python3 evaluar_personas.py persona_1m --s 60
  python3 evaluar_personas.py persona_2m --s 60
  python3 evaluar_personas.py persona_3m --s 60
  python3 evaluar_personas.py resumen        # junta todas las sesiones grabadas

Resultados: ~/pruebas_personas/<etiqueta>_<fecha>.csv  y  resumen.json
"""
import argparse
import csv
import json
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path

CARPETA = Path.home() / 'pruebas_personas'


def grabar(etiqueta, segundos):
    import rclpy
    from rclpy.node import Node
    from vision_msgs.msg import Detection2DArray

    CARPETA.mkdir(parents=True, exist_ok=True)
    ruta = CARPETA / f'{etiqueta}_{datetime.now():%Y%m%d_%H%M%S}.csv'
    f = open(ruta, 'w', newline='')
    w = csv.writer(f)
    w.writerow(['etiqueta', 't_rx_s', 't_img_s', 'latencia_s', 'n_det', 'score_max', 'alto_max_px'])

    class Grabador(Node):
        def __init__(self):
            super().__init__('evaluar_personas')
            self.n = 0
            self.create_subscription(Detection2DArray, '/camera/detections', self.cb, 10)

        def cb(self, msg):
            t_rx = self.get_clock().now().nanoseconds * 1e-9
            t_img = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            scores = [r.hypothesis.score for d in msg.detections for r in d.results]
            altos = [d.bbox.size_y for d in msg.detections]
            w.writerow([etiqueta, f'{t_rx:.4f}', f'{t_img:.4f}', f'{t_rx - t_img:.4f}',
                        len(msg.detections), f'{max(scores):.3f}' if scores else '',
                        f'{max(altos):.0f}' if altos else ''])
            self.n += 1

    rclpy.init()
    nodo = Grabador()
    print(f'Grabando "{etiqueta}" {segundos} s en {ruta} ...')
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < segundos:
            rclpy.spin_once(nodo, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    print(f'{nodo.n} imagenes evaluadas')
    if nodo.n == 0:
        print('No llego nada en /camera/detections: ¿estan corriendo camara, worker e inferencia?')
    nodo.destroy_node()
    rclpy.shutdown()
    f.close()


def resumen():
    filas = []
    for ruta in sorted(CARPETA.glob('*.csv')):
        with open(ruta) as f:
            filas += list(csv.DictReader(f))
    if not filas:
        sys.exit('No hay sesiones grabadas')
    res = {}
    for et in sorted({r['etiqueta'] for r in filas}):
        g = [r for r in filas if r['etiqueta'] == et]
        con = sum(1 for r in g if int(r['n_det']) > 0)
        lat = [float(r['latencia_s']) for r in g]
        t = sorted(float(r['t_rx_s']) for r in g)
        dur = t[-1] - t[0] if len(t) > 1 else 0
        d = {'imagenes': len(g), 'con_deteccion': con,
             'fraccion_con_deteccion': con / len(g),
             'latencia_media_ms': 1000 * statistics.mean(lat),
             'latencia_p95_ms': 1000 * sorted(lat)[int(0.95 * (len(lat) - 1))],
             'frecuencia_hz': (len(t) - 1) / dur if dur > 0 else None}
        if et == 'vacia':
            d['tasa_falsos_positivos'] = d.pop('fraccion_con_deteccion')
        else:
            d['tasa_deteccion'] = d.pop('fraccion_con_deteccion')
        res[et] = d
    (CARPETA / 'resumen.json').write_text(json.dumps(res, indent=2))
    print(json.dumps(res, indent=2))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('etiqueta', help="'vacia', 'persona_<algo>' o 'resumen'")
    ap.add_argument('--s', type=float, default=60.0, help='segundos de grabacion')
    a = ap.parse_args()
    if a.etiqueta == 'resumen':
        resumen()
    elif a.etiqueta == 'vacia' or a.etiqueta.startswith('persona'):
        grabar(a.etiqueta, a.s)
    else:
        sys.exit("La etiqueta debe ser 'vacia', 'persona_<algo>' o 'resumen'")
