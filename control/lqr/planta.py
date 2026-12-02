"""Planta actual del aeropendulo, leida de control/parametros.m (la misma que usa el PID).

theta en radianes desde la posicion colgada (0 colgado, pi/2 horizontal).
I theta'' = F(u) R - mgd sen(theta) - b theta',   F(u) = max(0, polyval(Fcuad, u)),  u en duty 0-255.
"""
import re
from pathlib import Path

import numpy as np

PARAMETROS_M = Path(__file__).resolve().parent.parent / "parametros.m"


def _matlab_a_python(expr):
    expr = re.sub(r"\[([^\]]*)\]", lambda m: "np.array([" + ",".join(m.group(1).split()) + "])", expr)
    expr = re.sub(r"ones\(1,\s*(\d+)\)", r"np.ones(\1)", expr)
    expr = re.sub(r"\bpi\b", "np.pi", expr)
    return re.sub(r"\bp\.(\w+)", r'P["\1"]', expr)


def leer_parametros(ruta=PARAMETROS_M):
    P = {}
    for linea in Path(ruta).read_text().splitlines():
        m = re.match(r"\s*p\.(\w+)\s*=\s*([^;%]+);", linea)
        if m:
            P[m.group(1)] = eval(_matlab_a_python(m.group(2)), {"np": np, "P": P})
    return P


P = leer_parametros()


def empuje(u, fKa=1.0):
    return np.maximum(0.0, fKa * np.polyval(P["Fcuad"], u))


def u_equilibrio(th0, mgd=None):
    """Duty que sostiene el brazo quieto en th0 [rad] (raiz de F(u) R = mgd sen th0)."""
    mgd = P["mgd"] if mgd is None else mgd
    objetivo = mgd * np.sin(th0) / P["R"]
    c = np.array(P["Fcuad"], dtype=float)
    c[-1] -= objetivo
    raices = np.roots(c)
    raices = raices[np.isreal(raices)].real
    raices = raices[(raices >= 0) & (raices <= P["u_max"])]
    return float(raices.min())


def lineal(th0):
    """A, B continuas en th0 [rad], estado [dtheta, omega], entrada du [duty]."""
    u0 = u_equilibrio(th0)
    dF = np.polyval(np.polyder(P["Fcuad"]), u0)
    k = P["R"] * dF / P["I"]
    A = np.array([[0.0, 1.0], [-P["w2"] * np.cos(th0), -P["a"]]])
    B = np.array([[0.0], [k]])
    return A, B, u0
