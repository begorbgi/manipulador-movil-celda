"""Cinematica, CLIK y revision de choques del cobot de 4 GDL.

Traduccion a Python (numpy) de Cobot_4GDL_CLIK_Gemelo.m (version con datos del CAD).
Mismas formulas, mismos nombres, mismas unidades (m, rad, s).

Convencion (igual que el .m):
  q = angulo de MOTOR en grados de SALIDA desde el REPOSO (brazo apoyado en sus topes),
      con el signo real de cada motor: es lo MISMO que se manda con "multi".
      q2 < 0 separa el eslabon 2 del piso; q3 < 0 eleva el eslabon 3; q4 > 0 baja la pinza.
  x = [x, y, z, phi] de la punta en el marco 0 (sobre el eje de q1, a la altura de la cara
      superior del pedestal; el piso esta en z = -0.074 m). phi: 0 = horizontal, -90 = abajo.
"""
from dataclasses import dataclass, field
import math

import numpy as np


def _rad(v):
    return np.deg2rad(np.asarray(v, dtype=float))


@dataclass
class Geometria:
    """Capsulas para la revision de choques [m] (validadas contra el CAD)."""
    z_piso: float = -0.074
    z_base: float = 0.0195
    R_base: float = 0.121
    r_hombro: float = 0.0552
    r_hombro_abajo: float = 0.113
    z_cuerpo: float = 0.1247
    r_cuerpo: float = 0.0993
    r_tubo3: float = 0.0191
    r_codo3: float = 0.0848
    L_muneca: float = 0.06
    r_muneca: float = 0.0545
    L_tubo4: float = 0.12
    r_tubo4: float = 0.0484
    r_pinza: float = 0.02          # PROVISIONAL
    margen: float = 0.005


@dataclass
class Parametros:
    # ---- 1. Robot (DH estandar corregida con el CAD) ----
    a: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.41761, 0.38000, 0.22000]))
    alpha: np.ndarray = field(default_factory=lambda: np.array([-math.pi / 2, 0.0, 0.0, 0.0]))
    d: np.ndarray = field(default_factory=lambda: np.array([0.17995, -0.07550, 0.0, 0.0]))
    theta_off: np.ndarray = field(default_factory=lambda: _rad([0.0, 13.091, -165.361, 180.0]))
    signo_dh: np.ndarray = field(default_factory=lambda: np.array([1.0, 1.0, -1.0, 1.0]))
    q_min: np.ndarray = field(default_factory=lambda: _rad([-90, -180, -315, -175]))
    q_max: np.ndarray = field(default_factory=lambda: _rad([90, 0, 0, 175]))
    g: Geometria = field(default_factory=Geometria)

    relacion: float = 48.0
    signo_real: np.ndarray = field(default_factory=lambda: np.array([1.0, 1.0, 1.0, 1.0]))
    id_nodo: tuple = (1, 2, 3, 4)
    offset_motor_vueltas: np.ndarray = field(default_factory=lambda: np.zeros(4))
    pinza_abierta_us: int = 1000
    pinza_cerrada_us: int = 1900
    t_pinza: float = 0.8

    # ---- 2. Controlador ----
    muneca_paralela: bool = True
    phi_ref: float = 0.0
    T: float = 0.02
    ctrl: str = "PI"
    Kp: float = 3.0
    KI: float = 0.0
    k1: float = 0.9
    k2: float = 0.6
    lambda_: float = 0.02          # "lambda" es palabra reservada en Python
    v_max: float = 0.15
    w_max: float = 0.6
    qd_max: np.ndarray = field(default_factory=lambda: 0.5 * np.ones(4))
    tol_pos: float = 1e-3
    tol_phi: float = math.radians(0.5)
    t_estable: float = 0.10
    t_max_paso: float = 12.0
    v_art: float = math.radians(5)   # igual que "perfil 5 10" del firmware
    a_art: float = math.radians(10)

    @property
    def z_piso(self):
        return self.g.z_piso


# ======================= FUNCIONES (iguales al .m) =======================

def envolver_angulo(a):
    return np.arctan2(np.sin(a), np.cos(a))


def dh_estandar(a, alpha, d, theta):
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0.0, sa, ca, d],
                     [0.0, 0.0, 0.0, 1.0]])


def fk_cobot(q, par):
    q = np.asarray(q, dtype=float).reshape(4)
    th = par.signo_dh * q + par.theta_off
    T = np.eye(4)
    puntos = np.zeros((3, 5))
    for i in range(4):
        T = T @ dh_estandar(par.a[i], par.alpha[i], par.d[i], th[i])
        puntos[:, i + 1] = T[:3, 3]
    return T, puntos


def tarea_cobot(q, par):
    q = np.asarray(q, dtype=float).reshape(4)
    T, _ = fk_cobot(q, par)
    th = par.signo_dh * q + par.theta_off
    return np.array([T[0, 3], T[1, 3], T[2, 3], envolver_angulo(-(th[1] + th[2] + th[3]))])


def jacobiano_tarea(q, par):
    q = np.asarray(q, dtype=float).reshape(4)
    h = 1e-6
    J = np.zeros((4, 4))
    for k in range(4):
        dq = np.zeros(4)
        dq[k] = h
        dx = tarea_cobot(q + dq, par) - tarea_cobot(q - dq, par)
        dx[3] = envolver_angulo(dx[3])
        J[:, k] = dx / (2 * h)
    return J


def q4_paralela(q, par):
    """q4 para que theta2 + theta3 + theta4 = -phi_ref (pinza con inclinacion phi_ref)."""
    q = np.asarray(q, dtype=float).reshape(4)
    th = par.signo_dh * q + par.theta_off
    th4 = envolver_angulo(-par.phi_ref - th[1] - th[2])
    return float(envolver_angulo((th4 - par.theta_off[3]) / par.signo_dh[3]))


def jacobiano_posicion(q, par):
    q = np.asarray(q, dtype=float).reshape(4)
    h = 1e-6
    J = np.zeros((3, 3))
    for k in range(3):
        qp, qm = q.copy(), q.copy()
        qp[k] += h
        qm[k] -= h
        qp[3] = q4_paralela(qp, par)
        qm[3] = q4_paralela(qm, par)
        J[:, k] = (tarea_cobot(qp, par)[:3] - tarea_cobot(qm, par)[:3]) / (2 * h)
    return J


def puntos_plano(q, par):
    """Puntos en el plano del brazo: [distancia horizontal al eje q1, altura z]."""
    q = np.asarray(q, dtype=float).reshape(4)
    th = par.signo_dh * q + par.theta_off
    e2 = -th[1]
    e3 = e2 - th[2]
    e4 = e3 - th[3]
    P2 = np.array([0.0, par.d[0]])
    P3 = P2 + par.a[1] * np.array([math.cos(e2), math.sin(e2)])
    P4 = P3 + par.a[2] * np.array([math.cos(e3), math.sin(e3)])
    u4 = np.array([math.cos(e4), math.sin(e4)])
    Ptcp = P4 + par.a[3] * u4
    return P2, P3, P4, Ptcp, u4


def dist_segmento(P, A, B):
    AB = B - A
    t = np.clip((AB @ (P - A[:, None])) / (AB @ AB), 0.0, 1.0)
    return np.linalg.norm(P - (A[:, None] + AB[:, None] * t), axis=0)


_LIN = np.linspace(0.0, 1.0, 25)


def zona_prohibida(q, par):
    """'' si la postura es segura; si no: 'piso' | 'base' | 'hombro' | 'limite'."""
    q = np.asarray(q, dtype=float).reshape(4)
    g = par.g
    if np.any(q < par.q_min - 1e-9) or np.any(q > par.q_max + 1e-9):
        return "limite"
    P2, P3, P4, Ptcp, u4 = puntos_plano(q, par)
    u34 = (P3 - P4) / np.linalg.norm(P3 - P4)
    E = P4 + g.L_tubo4 * u4
    caps = [(P3, P4, g.r_tubo3), (P4, P4 + g.L_muneca * u34, g.r_muneca), (P3, P3, g.r_codo3),
            (P4, E, g.r_tubo4), (E, Ptcp, g.r_pinza)]
    B0 = np.array([0.0, g.z_base])
    B1 = np.array([0.0, g.z_cuerpo])
    for a, b, r in caps:
        s = a[:, None] + (b - a)[:, None] * _LIN
        if np.any(s[1] - r < g.z_piso + g.margen):
            return "piso"
        cerca = np.abs(s[0]) <= g.R_base + r
        if np.any(s[1, cerca] - r < g.z_base + g.margen):
            return "base"
        dP2 = np.linalg.norm(s - P2[:, None], axis=0)
        arriba = s[1] >= P2[1]
        if (np.any(dP2[arriba] < r + g.r_hombro + g.margen)
                or np.any(dP2[~arriba] < r + g.r_hombro_abajo + g.margen)
                or np.any(dist_segmento(s, B0, B1) < r + g.r_cuerpo + g.margen)):
            return "hombro"
    return ""


@dataclass
class EstadoCtrl:
    integral: np.ndarray = field(default_factory=lambda: np.zeros(4))
    v: np.ndarray = field(default_factory=lambda: np.zeros(4))


def paso_controlador(q, est, x_obj, par):
    """UN periodo de control. Si el siguiente paso choca, q NO cambia e info['bloqueo'] dice por que."""
    if par.muneca_paralela:
        return paso_muneca_paralela(q, est, x_obj, par)
    q = np.asarray(q, dtype=float).reshape(4)
    x_obj = np.asarray(x_obj, dtype=float).reshape(4)
    x = tarea_cobot(q, par)
    eta = x - x_obj
    eta[3] = envolver_angulo(eta[3])
    if par.ctrl == "PI":
        u = -par.Kp * eta - par.KI * est.integral
    else:
        u = -par.k1 * np.sqrt(np.abs(eta)) * np.sign(eta) + est.v
    saturado = False
    nv = np.linalg.norm(u[:3])
    if nv > par.v_max:
        u[:3] *= par.v_max / nv
        saturado = True
    if abs(u[3]) > par.w_max:
        u[3] = math.copysign(par.w_max, u[3])
        saturado = True
    J = jacobiano_tarea(q, par)
    qd = J.T @ np.linalg.solve(J @ J.T + par.lambda_ ** 2 * np.eye(4), u)
    e = np.max(np.abs(qd) / par.qd_max)
    if e > 1:
        qd /= e
        saturado = True
    if not saturado:
        est.integral = est.integral + eta * par.T
        est.v = est.v - par.k2 * np.sign(eta) * par.T
    q_nuevo = np.minimum(np.maximum(q + par.T * qd, par.q_min), par.q_max)
    bloqueo = zona_prohibida(q_nuevo, par)
    if not bloqueo:
        q = q_nuevo
    return q, est, {"bloqueo": bloqueo, "eta": eta, "qd": qd}


def paso_muneca_paralela(q, est, x_obj, par):
    """CLIK de 3 ejes: q1..q3 llevan la punta a x_obj[:3]; q4 deja la pinza paralela al piso."""
    q = np.asarray(q, dtype=float).reshape(4)
    p_obj = np.asarray(x_obj, dtype=float).reshape(4)[:3]
    x = tarea_cobot(q, par)
    eta = x[:3] - p_obj
    u = -par.Kp * eta - par.KI * est.integral[:3]
    saturado = False
    nv = np.linalg.norm(u)
    if nv > par.v_max:
        u = u * par.v_max / nv
        saturado = True
    J = jacobiano_posicion(q, par)
    qd3 = J.T @ np.linalg.solve(J @ J.T + par.lambda_ ** 2 * np.eye(3), u)
    e = np.max(np.abs(qd3) / par.qd_max[:3])
    if e > 1:
        qd3 = qd3 / e
        saturado = True
    if not saturado:
        est.integral[:3] = est.integral[:3] + eta * par.T
    q_nuevo = q.copy()
    q_nuevo[:3] = np.minimum(np.maximum(q[:3] + par.T * qd3, par.q_min[:3]), par.q_max[:3])
    q_nuevo[3] = q4_paralela(q_nuevo, par)
    bloqueo = zona_prohibida(q_nuevo, par)
    info = {"bloqueo": bloqueo, "eta": np.r_[eta, 0.0],
            "qd": np.r_[qd3, (q_nuevo[3] - q[3]) / par.T]}
    if not bloqueo:
        q = q_nuevo
    return q, est, info


def duracion(D, v, a):
    return D / v + v / a if D > v * v / a else 2 * math.sqrt(D / a)


def avance(t, D, v, a):
    T = duracion(D, v, a)
    if D > v * v / a:
        ta, vp = v / a, v
    else:
        ta = math.sqrt(D / a)
        vp = a * ta
    if t <= ta:
        return 0.5 * a * t * t
    if t <= T - ta:
        return 0.5 * a * ta * ta + vp * (t - ta)
    if t < T:
        return D - 0.5 * a * (T - t) ** 2
    return D


def articular_a_vueltas_motor(q, par):
    return par.offset_motor_vueltas + par.signo_real * np.asarray(q).reshape(4) * par.relacion / (2 * math.pi)


# ======================= POSES Y SECUENCIA (seccion 3 y 4 del .m) =======================

def poses(par):
    q_reposo = _rad([0, 0, 0, 0])
    q_trabajo = _rad([0, -29.8, -2.1, 0])
    if par.muneca_paralela:
        q_lista = _rad([0, -82.5, -312.1, 0])
        q_lista[3] = q4_paralela(q_lista, par)
    else:
        q_lista = _rad([0, -100, -280, -120])
    return q_reposo, q_trabajo, q_lista


def p_art(nombre, q_obj, sin_revisar, paralela=False):
    return {"nombre": nombre, "tipo": "art", "obj": np.asarray(q_obj, dtype=float),
            "sin_revisar": sin_revisar, "paralela": paralela, "pinza": None}


def p_tarea(nombre, x_obj):
    return {"nombre": nombre, "tipo": "tarea", "obj": np.asarray(x_obj, dtype=float),
            "sin_revisar": 0.0, "paralela": False, "pinza": None}


def p_pinza(nombre, estado):
    return {"nombre": nombre, "tipo": "pinza", "obj": None, "sin_revisar": 0.0,
            "paralela": False, "pinza": estado}


def secuencia_demo(par, pieza=None, entrega=None, h=0.10):
    """La misma secuencia de la seccion 4 del .m (pieza y entrega vendran de la camara)."""
    q_reposo, q_trabajo, q_lista = poses(par)
    g = par.g
    if pieza is None:
        pieza = np.array([0.45, 0.10, g.z_piso + 0.07]) if par.muneca_paralela \
            else np.array([0.40, 0.10, g.z_piso + 0.03])
    if entrega is None:
        entrega = np.array([0.20, -0.45, g.z_piso + 0.07]) if par.muneca_paralela \
            else np.array([0.30, -0.30, g.z_piso + 0.03])
    arriba = np.array([0.0, 0.0, h])
    ab = math.radians(-90)
    return [
        p_art("Inicio (reposo -> trabajo)", q_trabajo, math.radians(15)),
        p_art("Ir a pose lista", q_lista, 0.0),
        p_pinza("Abrir pinza", 0),
        p_tarea("Sobre la pieza", np.r_[pieza + arriba, ab]),
        p_tarea("Bajar a la pieza", np.r_[pieza, ab]),
        p_pinza("Cerrar pinza", 1),
        p_tarea("Subir con la pieza", np.r_[pieza + arriba, ab]),
        p_tarea("Sobre la entrega", np.r_[entrega + arriba, ab]),
        p_tarea("Bajar a la entrega", np.r_[entrega, ab]),
        p_pinza("Abrir pinza", 0),
        p_tarea("Subir", np.r_[entrega + arriba, ab]),
        p_art("Regresar a lista", q_lista, 0.0, True),
        p_art("Regresar a trabajo", q_trabajo, 0.0),
    ]


def ejecutar(par, q0, pasos):
    """Igual que ejecutar() del .m. Ademas guarda la trayectoria de cada paso (para la NUC)."""
    q = np.asarray(q0, dtype=float).reshape(4).copy()
    t = 0.0
    pinza = 0
    ts, qs, pins, resumen = [], [], [], []
    completa = True
    for p in pasos:
        estado = "OK"
        tray = [q.copy()]
        if p["tipo"] == "art":
            dq = p["obj"] - q
            D = float(np.max(np.abs(dq)))
            if D > 0:
                Tm = duracion(D, par.v_art, par.a_art)
                qa = q.copy()
                for n in range(1, math.ceil(Tm / par.T - 1e-9) + 1):
                    s = avance(min(n * par.T, Tm), D, par.v_art, par.a_art) / D
                    qn = qa + s * dq
                    if p["paralela"] and par.muneca_paralela:
                        qn[3] = q4_paralela(qn, par)
                    if np.max(np.abs(qn - qa)) > p["sin_revisar"]:
                        m = zona_prohibida(qn, par)
                        if m:
                            estado = "BLOQUEADO (%s)" % m
                            break
                    q = qn
                    t += par.T
                    ts.append(t); qs.append(q.copy()); pins.append(pinza); tray.append(q.copy())
        elif p["tipo"] == "tarea":
            est = EstadoCtrl()
            n_est = 0
            llego = False
            for _ in range(round(par.t_max_paso / par.T)):
                q, est, info = paso_controlador(q, est, p["obj"], par)
                t += par.T
                ts.append(t); qs.append(q.copy()); pins.append(pinza); tray.append(q.copy())
                if info["bloqueo"]:
                    estado = "BLOQUEADO (%s)" % info["bloqueo"]
                    break
                eta = info["eta"]
                if np.linalg.norm(eta[:3]) <= par.tol_pos and (
                        par.muneca_paralela or abs(eta[3]) <= par.tol_phi):
                    n_est += 1
                else:
                    n_est = 0
                if n_est * par.T >= par.t_estable:
                    llego = True
                    break
            if not llego and estado == "OK":
                estado = "NO LLEGO"
        else:
            pinza = p["pinza"]
            for _ in range(round(par.t_pinza / par.T)):
                t += par.T
                ts.append(t); qs.append(q.copy()); pins.append(pinza)
        resumen.append({"nombre": p["nombre"], "tipo": p["tipo"], "t_fin": t, "estado": estado,
                        "q_final": q.copy(), "pinza": pinza, "tray": np.array(tray),
                        "sin_revisar": p["sin_revisar"]})
        if estado != "OK":
            completa = False
            break
    return {"t": np.array(ts), "q": np.array(qs).T if qs else np.zeros((4, 0)),
            "pinza": np.array(pins), "resumen": resumen, "completa": completa}


# ============ De trayectoria a comandos "multi" (lo que agrega la NUC) ============

def revisar_recta(qa, qb, par, sin_revisar=0.0, q_inicio=None):
    """Revisa el camino en linea recta de angulos (asi mueve 'multi'). '' si es seguro.

    sin_revisar: los primeros grados desde q_inicio no se revisan (el brazo arranca
    apoyado en sus topes; igual que el .m).
    """
    q_inicio = qa if q_inicio is None else q_inicio
    dmax = float(np.max(np.abs(qb - qa)))
    n = max(5, int(math.ceil(math.degrees(dmax))))      # una revision por grado
    for k in range(1, n + 1):
        q = qa + (qb - qa) * k / n
        if np.max(np.abs(q - q_inicio)) <= sin_revisar:
            continue
        m = zona_prohibida(q, par)
        if m:
            return "%s en q = %s deg" % (m, np.round(np.degrees(q), 1).tolist())
    return ""


def puntos_de_paso(tray, par, tol_pos=0.005, tol_phi=math.radians(2.0), max_deg=170.0):
    """Elige pocos puntos de la trayectoria tal que ir en linea recta de angulos entre ellos
    (como mueve 'multi') se aparta a lo mas tol_pos [m] de la punta y tol_phi de la pinza,
    y ningun motor gira mas de max_deg en un solo comando. Devuelve lista de q."""
    tray = np.asarray(tray)
    if len(tray) < 2:
        return []
    X = np.array([tarea_cobot(q, par) for q in tray])
    lim = math.radians(max_deg)

    def recta_ok(i, j):
        qi, qj = tray[i], tray[j]
        dq = qj - qi
        if np.max(np.abs(dq)) > lim:
            return False
        n2 = float(dq @ dq)
        for k in range(i + 1, j):
            s = 0.0 if n2 == 0 else min(1.0, max(0.0, float((tray[k] - qi) @ dq) / n2))
            xq = tarea_cobot(qi + s * dq, par)
            if (np.linalg.norm(xq[:3] - X[k, :3]) > tol_pos
                    or abs(envolver_angulo(xq[3] - X[k, 3])) > tol_phi):
                return False
        return True

    puntos = []
    i, ultimo = 0, len(tray) - 1
    while i < ultimo:
        lo, hi = i + 1, ultimo          # busqueda binaria del punto mas lejano que cumple
        mejor = i + 1
        while lo <= hi:
            mid = (lo + hi) // 2
            if recta_ok(i, mid):
                mejor, lo = mid, mid + 1
            else:
                hi = mid - 1
        puntos.append(tray[mejor].copy())
        i = mejor
    if np.max(np.abs(tray[-1] - tray[0])) > 0 and len(puntos) == 0:
        puntos.append(tray[-1].copy())
    return puntos
