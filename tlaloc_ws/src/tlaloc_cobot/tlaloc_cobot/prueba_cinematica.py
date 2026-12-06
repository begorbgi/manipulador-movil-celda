"""Prueba de la traduccion: debe imprimir lo MISMO que Cobot_4GDL_CLIK_Gemelo.m (secciones 3, 4 y 6).

Uso:  ros2 run tlaloc_cobot prueba_cinematica      (o: python3 -m tlaloc_cobot.prueba_cinematica)
Ademas muestra cuantos comandos "multi" mandaria la NUC en cada paso.
"""
import math
import time

import numpy as np

from tlaloc_cobot.cinematica import (Parametros, poses, tarea_cobot, zona_prohibida,
                                     jacobiano_tarea, secuencia_demo, ejecutar,
                                     articular_a_vueltas_motor, puntos_de_paso)


def main():
    par = Parametros()
    q_reposo, q_trabajo, q_lista = poses(par)
    for nom, qq in (("q_reposo", q_reposo), ("q_trabajo", q_trabajo), ("q_lista", q_lista)):
        x = tarea_cobot(qq, par)
        print("%-10s TCP = [%6.3f %6.3f %6.3f] m  phi = %6.1f deg  | choque: %s"
              % (nom, x[0], x[1], x[2], math.degrees(x[3]), zona_prohibida(qq, par) or "ninguno"))
    dq = 1e-4 * np.array([1, -1, 1, -1])
    print("Chequeo Jacobiano (debe ser ~0): %.2e" % np.linalg.norm(
        tarea_cobot(q_lista + dq, par) - tarea_cobot(q_lista, par) - jacobiano_tarea(q_lista, par) @ dq))

    t0 = time.monotonic()
    sec = ejecutar(par, q_reposo, secuencia_demo(par))
    t_calc = time.monotonic() - t0

    print('\n%-3s %-28s %8s %-10s %-38s %s' % ("#", "Paso", "t_fin[s]", "estado",
                                               'q motor final [deg] ("multi")', "phi pinza"))
    for i, r in enumerate(sec["resumen"], 1):
        xr = tarea_cobot(r["q_final"], par)
        q = np.degrees(r["q_final"])
        print("%-3d %-28s %8.2f %-10s [%7.1f %7.1f %7.1f %7.1f]   %6.1f deg"
              % (i, r["nombre"], r["t_fin"], r["estado"], *q, math.degrees(xr[3])))
    if sec["completa"]:
        print("Secuencia completa en %.1f s." % sec["t"][-1])
    else:
        print("*** SECUENCIA DETENIDA: %s ***" % sec["resumen"][-1]["estado"])

    print("\nVUELTAS DE MOTOR al final de cada paso (comando 0x0C = offset_reposo + vueltas):")
    for i, r in enumerate(sec["resumen"], 1):
        print("%-3d %-28s [%9.4f %9.4f %9.4f %9.4f]"
              % (i, r["nombre"], *articular_a_vueltas_motor(r["q_final"], par)))

    print("\nCOMANDOS QUE MANDARIA LA NUC (calculo: %.2f s):" % t_calc)
    for i, r in enumerate(sec["resumen"], 1):
        if r["tipo"] == "pinza":
            print("%-3d %-28s pinza %s" % (i, r["nombre"], "CERRAR" if r["pinza"] else "ABRIR"))
            continue
        pts = puntos_de_paso(r["tray"], par)
        q_prev = r["tray"][0]
        cmds = []
        for qp in pts:
            d = np.degrees(qp - q_prev)
            cmds.append("multi " + " ".join("%d %.2f" % (k + 1, v) for k, v in enumerate(d) if abs(v) >= 0.05))
            q_prev = qp
        print("%-3d %-28s %d comando(s): %s" % (i, r["nombre"], len(cmds), " | ".join(cmds)))


if __name__ == "__main__":
    main()
