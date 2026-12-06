"""Protocolo de texto del firmware CAN_MOTORFinal (S32K312).

Comandos con verificacion:  $comando*HH\\r\\n   (HH = XOR en hex de lo que va entre $ y *)
Telemetria (TELE <hz>):
  @E,<ms>;<id>,<pos_mdeg>,<vel_mdeg_s>,<estado>,<error_hex>,<sostenido>,<edad_enc_ms>,<reductor_x100>;...
  pos/vel en milesimas de grado del EJE DE SALIDA.
Respuestas de movimiento (multi):
  "[MOVE] OK"         -> llego
  "[MOVE] PARO"       -> cancelado por paro
  "[MOVE] INCOMPLETO" -> fallo
"""


def trama(comando: str) -> bytes:
    x = 0
    for c in comando.encode("ascii"):
        x ^= c
    return f"${comando}*{x:02X}\r\n".encode("ascii")


def parsear_telemetria(linea: str):
    """Devuelve {id: dict} o None si la linea no trae @E."""
    i = linea.find("@E,")
    if i < 0:
        return None
    partes = linea[i + 3:].strip().split(";")
    motores = {}
    for p in partes[1:]:
        campos = p.split(",")
        if len(campos) < 8:
            continue
        try:
            motores[int(campos[0])] = {
                "pos_deg": int(campos[1]) / 1000.0,
                "vel_deg_s": int(campos[2]) / 1000.0,
                "estado": int(campos[3]),
                "error": int(campos[4], 16),
                "sostenido": campos[5] == "1",
                "edad_ms": int(campos[6]),
            }
        except ValueError:
            continue
    return motores
