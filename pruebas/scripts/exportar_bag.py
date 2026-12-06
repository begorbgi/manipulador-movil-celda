#!/usr/bin/env python3
"""Exporta un rosbag2 (mcap o db3) a un CSV por topico, con cada mensaje en JSON.

Uso (en la NUC, con ROS 2 Jazzy cargado):
  source /opt/ros/jazzy/setup.bash
  python3 exportar_bag.py ~/tlaloc_ws/pruebas/ekf_reinicio
Crea <bag>_csv/ con un archivo por topico (t_bag_s, mensaje_json).
"""
import csv
import json
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    bag = Path(sys.argv[1]).expanduser()
    meta = (bag / 'metadata.yaml').read_text()
    storage = 'mcap' if 'mcap' in meta else 'sqlite3'
    salida = bag.parent / f'{bag.name}_csv'
    salida.mkdir(exist_ok=True)

    lector = rosbag2_py.SequentialReader()
    lector.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage),
                rosbag2_py.ConverterOptions('', ''))
    tipos = {t.name: t.type for t in lector.get_all_topics_and_types()}
    archivos, escritores, cuentas = {}, {}, {}
    while lector.has_next():
        topico, datos, t_ns = lector.read_next()
        if topico not in escritores:
            nombre = topico.strip('/').replace('/', '__') + '.csv'
            archivos[topico] = open(salida / nombre, 'w', newline='')
            escritores[topico] = csv.writer(archivos[topico])
            escritores[topico].writerow(['t_bag_s', 'mensaje_json'])
            cuentas[topico] = 0
        try:
            msg = deserialize_message(datos, get_message(tipos[topico]))
            txt = json.dumps(message_to_ordereddict(msg), separators=(',', ':'))
        except Exception as e:  # tipo no disponible: se registra y se sigue
            txt = json.dumps({'error': str(e)})
        escritores[topico].writerow([f'{t_ns * 1e-9:.6f}', txt])
        cuentas[topico] += 1
    for f in archivos.values():
        f.close()
    for t, n in sorted(cuentas.items()):
        print(f'{n:6d}  {t}  ({tipos[t]})')
    print(f'CSV en {salida}')


if __name__ == '__main__':
    main()
