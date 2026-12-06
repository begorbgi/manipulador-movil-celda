"""Credenciales MQTT de los puentes de Tlaloc.

Orden de busqueda:
  1. Variables de entorno TLALOC_MQTT_USER y TLALOC_MQTT_PASS.
  2. Archivo ~/.config/tlaloc/mqtt.env (o la ruta en TLALOC_MQTT_CRED) con:
       TLALOC_MQTT_USER=nuc
       TLALOC_MQTT_PASS=...
     El archivo debe tener permisos 600.

Si no se encuentran, el nodo NO arranca (falla cerrada): sin status_bridge el
motion_safety_gate no recibe el estado del paro y el movimiento sigue bloqueado.
"""
import os
from pathlib import Path


def _leer_archivo(ruta: Path) -> dict:
    valores = {}
    if not ruta.is_file():
        return valores
    for linea in ruta.read_text(encoding='utf-8').splitlines():
        linea = linea.strip()
        if not linea or linea.startswith('#') or '=' not in linea:
            continue
        clave, valor = linea.split('=', 1)
        valores[clave.strip()] = valor.strip()
    return valores


def cargar_credenciales():
    usuario = os.environ.get('TLALOC_MQTT_USER')
    clave = os.environ.get('TLALOC_MQTT_PASS')
    if usuario and clave:
        return usuario, clave
    ruta = Path(os.environ.get(
        'TLALOC_MQTT_CRED',
        str(Path.home() / '.config' / 'tlaloc' / 'mqtt.env')))
    valores = _leer_archivo(ruta)
    usuario = usuario or valores.get('TLALOC_MQTT_USER')
    clave = clave or valores.get('TLALOC_MQTT_PASS')
    if not usuario or not clave:
        raise RuntimeError(
            f'Faltan credenciales MQTT: define TLALOC_MQTT_USER/TLALOC_MQTT_PASS '
            f'o crea {ruta}')
    return usuario, clave


def aplicar_credenciales(cliente):
    usuario, clave = cargar_credenciales()
    cliente.username_pw_set(usuario, clave)
