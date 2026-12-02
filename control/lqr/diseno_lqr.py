"""LQR con integral (LQI) discreto para el aeropendulo, sobre la planta actual de parametros.m.

Estado aumentado x = [theta - r, omega, z] con z_{k+1} = z_k + Ts (theta - r).
Ley: u = u0(r) - K x, con u0(r) el duty de equilibrio (prealimentacion) y K programada por angulo.
theta lo da el AS5600 y omega el giroscopio del MPU6050, como en firmware/control-pid.
"""
import itertools
import json
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

import planta as pl

P = pl.P
TS = P["Ts"]
PUNTOS_GRADOS = [30, 45, 60, 75, 90, 105, 120, 135, 150, 160]
AQUI = Path(__file__).resolve().parent

# Bryson: desviacion maxima aceptable de cada estado y de la entrada.
# Elegidos para que el cruce quede en 16-19 rad/s, como el PID (17-22): mas ancho de banda mete ruido
# del sensor en u y se acerca a la dinamica del motor, que no esta modelada.
PESOS = dict(th_max=np.deg2rad(10.0), w_max=np.deg2rad(90.0), z_max=np.deg2rad(5.0), u_max=10.0)


def discreta_aumentada(th0, fI=1.0, fb=1.0, fKa=1.0, fmgd=1.0):
    """Planta discreta (ZOH) aumentada con el integrador; los factores perturban la planta real."""
    A, B, u0 = pl.lineal(th0)
    if (fI, fb, fKa, fmgd) != (1, 1, 1, 1):
        A = np.array([[0.0, 1.0], [-P["w2"] * fmgd / fI * np.cos(th0), -P["a"] * fb / fI]])
        B = B * fKa / fI
    Ad, Bd, *_ = cont2discrete((A, B, np.eye(2), np.zeros((2, 1))), TS, "zoh")
    Aa = np.zeros((3, 3))
    Aa[:2, :2] = Ad
    Aa[2, 0] = TS
    Aa[2, 2] = 1.0
    Ba = np.vstack([Bd, [[0.0]]])
    return Aa, Ba, u0


def bryson(th_max, w_max, z_max, u_max):
    return np.diag([1 / th_max**2, 1 / w_max**2, 1 / z_max**2]), np.array([[1 / u_max**2]])


def dlqr(A, B, Q, R):
    S = solve_discrete_are(A, B, Q, R)
    return np.linalg.solve(R + B.T @ S @ B, B.T @ S @ A)


def diseno(th0, pesos=PESOS):
    A, B, _ = discreta_aumentada(th0)
    return dlqr(A, B, *bryson(**pesos))


def ganancia_programada(tabla):
    """K(r) por interpolacion lineal entre los puntos de diseno (r en rad)."""
    ths = np.deg2rad(sorted(tabla))
    Ks = np.array([tabla[t] for t in sorted(tabla)])
    return lambda r: np.array([np.interp(r, ths, Ks[:, i]) for i in range(Ks.shape[1])])


def margenes(th0, K, n=4000):
    """Lazo abierto cortado en la entrada de la planta: MF, frecuencia de cruce y min |1 + L|."""
    A, B, _ = discreta_aumentada(th0)
    w = np.logspace(-2, np.log10(np.pi / TS) - 1e-3, n)
    L = np.array([(K @ np.linalg.solve(np.exp(1j * wi * TS) * np.eye(3) - A, B)).item() for wi in w])
    cruces = np.where(np.diff(np.sign(np.abs(L) - 1)))[0]
    mf = min(180 - abs(np.degrees(np.angle(L[i]))) for i in cruces) if len(cruces) else np.nan
    return dict(MF=float(mf), wc=float(w[cruces[0]]) if len(cruces) else np.nan,
                dist_menos1=float(np.min(np.abs(1 + L))))


# casos de robustez: los mismos rangos que usa el PID en simulacion_escalones.m y algo mas
ESQUINAS = dict(fI=(0.86, 1.16), fb=(0.5, 2.0), fKa=(0.8, 1.2), fmgd=(0.9, 1.3))


def peor_radio(th0, K):
    peor = 0.0
    for combo in itertools.product(*ESQUINAS.values()):
        A, B, _ = discreta_aumentada(th0, **dict(zip(ESQUINAS, combo)))
        peor = max(peor, max(abs(np.linalg.eigvals(A - B @ K))))
    return peor


def main():
    print(f"planta: mgd/I = {P['w2']} 1/s^2, b/I = {P['a']} 1/s, I = {P['I']:.3e} kg m^2, Ts = {TS} s")
    print("pesos de Bryson:", {k: round(float(np.degrees(v)) if k != "u_max" else float(v), 2) for k, v in PESOS.items()},
          "(grados, grados/s, grados*s, duty)")
    ganancias, tabla = {}, []
    K90 = diseno(np.deg2rad(90))
    for t in PUNTOS_GRADOS:
        th0 = np.deg2rad(t)
        A, B, u0 = discreta_aumentada(th0)
        K = diseno(th0)
        ganancias[t] = K.ravel().tolist()
        polos_z = np.linalg.eigvals(A - B @ K)
        polos_s = np.log(polos_z.astype(complex)) / TS
        m = margenes(th0, K)
        fila = dict(punto=t, u0=round(u0, 1),
                    K_duty_por_grado=[round(float(v), 3) for v in np.radians(K.ravel())],
                    polos_s=[complex(round(p.real, 2), round(p.imag, 2)) for p in polos_s],
                    MF=round(m["MF"], 1), wc=round(m["wc"], 1), dist_menos1=round(m["dist_menos1"], 3),
                    peor_radio=round(float(peor_radio(th0, K)), 4),
                    peor_radio_K90=round(float(peor_radio(th0, K90)), 4))
        tabla.append(fila)

    print("\n th0  u0    Kth    Kw     Kz   [duty/grado, duty/(grado/s), duty/(grado*s)]   "
          "polos [1/s]                      MF   wc   |1+L|min  peor radio (K propia / K de 90)")
    for f in tabla:
        polos = " ".join(f"{p.real:+.1f}{p.imag:+.1f}j" for p in f["polos_s"])
        print(f"{f['punto']:4d} {f['u0']:5.1f} {f['K_duty_por_grado'][0]:6.3f} {f['K_duty_por_grado'][1]:6.3f} "
              f"{f['K_duty_por_grado'][2]:6.3f}   {polos:42s} {f['MF']:5.1f} {f['wc']:5.1f} {f['dist_menos1']:6.3f}"
              f"   {f['peor_radio']:.4f} / {f['peor_radio_K90']:.4f}")

    salida = dict(planta={k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in P.items()},
                  Ts=TS, pesos={k: float(v) for k, v in PESOS.items()},
                  estado="[theta - r (rad), omega (rad/s), z = suma Ts (theta - r) (rad s)]",
                  ganancias_SI=ganancias,
                  tabla=[{**f, "polos_s": [[p.real, p.imag] for p in f["polos_s"]]} for f in tabla])
    (AQUI / "diseno_lqr.json").write_text(json.dumps(salida, indent=2))
    print("\n-> diseno_lqr.json")


if __name__ == "__main__":
    main()
