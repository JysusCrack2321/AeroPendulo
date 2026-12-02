"""Simulacion no lineal del LQI frente al PID actual, en las mismas condiciones que simular_pid.m:
Ts = 10 ms, PWM entero 0-255, F(u) cuadratica medida, ruido y cuantizacion del AS5600, RK4 con 10 subpasos.
El LQI ademas usa omega del giroscopio (ruido medido con el motor encendido, ~3 grados/s).
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import diseno_lqr as d
import planta as pl

P = pl.P
TS = P["Ts"]
SIGMA_GIRO = np.deg2rad(3.0)      # std de omega_imu en tramos quietos de pid_monitor_20261111_114718.csv
SESGO_GIRO = np.deg2rad(0.3)      # sesgo residual tras la calibracion
AQUI = Path(__file__).resolve().parent
FIGS = AQUI / "figuras"


def ley_lqi(tabla):
    Kr = d.ganancia_programada(tabla)
    est = dict(z=0.0)

    def u(r, y, w_med):
        K = Kr(r)
        e = y - r
        u_eq = pl.u_equilibrio(r)
        z_nueva = est["z"] + TS * e
        libre = u_eq - (K[0] * e + K[1] * w_med + K[2] * z_nueva)
        if not ((libre > P["u_max"] and e < 0) or (libre < 0 and e > 0)):
            est["z"] = z_nueva
        return u_eq - (K[0] * e + K[1] * w_med + K[2] * est["z"])
    return u


def ley_pid():
    """El PID de firmware/control-pid (misma discretizacion que simular_pid.m), en grados."""
    Kp, Ki, Kd, Tf, beta = (P[k] for k in ("Kp", "Ki", "Kd", "Tf", "beta"))
    est = dict(i=0.0, dv=0.0, y_ant=None, e_ant=None)

    def u(r, y, _w):
        r, y = np.degrees(r), np.degrees(y)
        if est["y_ant"] is None:
            est.update(i=Kp * (1 - beta) * y, y_ant=y, e_ant=r - y)
        e = r - y
        est["dv"] = (2 * Tf - TS) / (2 * Tf + TS) * est["dv"] - 2 * Kd / (2 * Tf + TS) * (y - est["y_ant"])
        i_nueva = est["i"] + Ki * TS / 2 * (e + est["e_ant"])
        libre = Kp * (beta * r - y) + i_nueva + est["dv"]
        if not ((libre > P["u_max"] and e > 0) or (libre < 0 and e < 0)):
            est["i"] = i_nueva
        est["y_ant"], est["e_ant"] = y, e
        return Kp * (beta * r - y) + est["i"] + est["dv"]
    return u


def simular(ley, ref, t_fin, pert=lambda t: 0.0, fI=1.0, fKa=1.0, fb=1.0, m_extra=0.0, r_extra=0.0,
            ruido=True, semilla=1):
    rng = np.random.default_rng(semilla)
    I = P["I"] * fI + m_extra * r_extra**2
    mgd = P["mgd"] + m_extra * P["g"] * r_extra
    b = P["b"] * fb

    def f(t, x, u):
        return np.array([x[1], (pl.empuje(u, fKa) * P["R"] - mgd * np.sin(x[0]) - b * x[1] + pert(t)) / I])

    n, sub = int(round(t_fin / TS)), 10
    h = TS / sub
    x = np.zeros(2)
    reg = np.zeros((n, 5))
    for k in range(n):
        t = k * TS
        y, w_med = x[0], x[1]
        if ruido:
            q = np.radians(P["q_theta"])
            y = np.round((x[0] + np.radians(P["sigma_theta"]) * rng.normal()) / q) * q
            w_med = x[1] + SESGO_GIRO + SIGMA_GIRO * rng.normal()
        r = np.radians(ref(t))
        u = float(np.clip(np.round(ley(r, y, w_med)), 0, P["u_max"]))
        reg[k] = (t, np.degrees(r), np.degrees(y), np.degrees(x[0]), u)
        for j in range(sub):
            tj = t + j * h
            k1 = f(tj, x, u)
            k2 = f(tj + h / 2, x + h / 2 * k1, u)
            k3 = f(tj + h / 2, x + h / 2 * k2, u)
            k4 = f(tj + h, x + h * k3, u)
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return dict(zip(("t", "r", "y", "th", "u"), reg.T))


def metricas(s):
    """Igual que metricas_escalones.m: ts con banda max(2 %, 1 grado) y y suavizada 0.2 s; ess en los ultimos 2 s."""
    t, r, y, u = s["t"], s["r"], s["y"], s["u"]
    ini = np.r_[0, np.where(np.abs(np.diff(r)) > 1e-6)[0] + 1]
    fin = np.r_[ini[1:], len(t)]
    filas = []
    for k, (a, b) in enumerate(zip(ini, fin)):
        tk = t[a:b] - t[a]
        r0 = np.mean(y[:5]) if k == 0 else r[a - 1]
        r1 = r[a]
        D = r1 - r0
        ventana = np.ones(20)
        ys = np.convolve(y[a:b], ventana, mode="same") / np.convolve(np.ones(b - a), ventana, mode="same")
        Mp = max(0.0, 100 * (max((ys - r0) / D) - 1))
        fuera = np.where(np.abs(ys - r1) > max(0.02 * abs(D), 1))[0]
        ts = 0.0 if len(fuera) == 0 else (np.inf if fuera[-1] == len(ys) - 1 else tk[fuera[-1] + 1])
        cola = tk > tk[-1] - 2
        filas.append(dict(desde=round(r0), hasta=round(r1), Mp=Mp, ts=ts, ess=float(np.mean(r1 - y[a:b][cola])),
                          IAE=float(np.sum(np.abs(r1 - y[a:b])) * TS), u_max=float(u[a:b].max()),
                          u_std=float(np.std(u[a:b][cola]))))
    return filas


def escalera(valores, dur):
    tc = np.r_[0, np.cumsum(dur)]
    return (lambda t: valores[min(len(valores) - 1, np.searchsorted(tc, t, side="right") - 1)]), tc[-1] - TS


def main():
    FIGS.mkdir(exist_ok=True)
    tabla = {int(k): v for k, v in json.loads((AQUI / "diseno_lqr.json").read_text())["ganancias_SI"].items()}
    k90 = {90: tabla[90]}

    # 1) secuencia del firmware: 45 90 105 120 135 150 135 120 105 90 45, 10 s cada uno
    ref, t_fin = escalera(list(P["sec_ref"]), list(P["sec_dur"]))
    sims = {"PID": simular(ley_pid(), ref, t_fin),
            "LQI programado": simular(ley_lqi(tabla), ref, t_fin),
            "LQI con K de 90°": simular(ley_lqi(k90), ref, t_fin)}
    print("Secuencia del firmware (simulacion no lineal)")
    print(f"{'':6s}" + "".join(f"{n:>34s}" for n in sims))
    print(f"{'paso':>9s}" + "   Mp[%]  ts[s] ess[°] u_std" * len(sims))
    M = {n: metricas(s) for n, s in sims.items()}
    for i, f0 in enumerate(M["PID"]):
        linea = f"{f0['desde']:4d}->{f0['hasta']:3d} "
        for n in sims:
            f = M[n][i]
            linea += f"   {f['Mp']:6.1f} {f['ts']:6.2f} {f['ess']:+6.2f} {f['u_std']:5.1f}"
        print(linea)

    fig, ax = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    for (n, s), c in zip(sims.items(), ("tab:gray", "tab:red", "tab:blue")):
        ax[0].plot(s["t"], s["y"], color=c, lw=0.9, label=n)
        ax[1].plot(s["t"], s["u"], color=c, lw=0.6, label=n)
        ax[2].plot(s["t"], s["r"] - s["y"], color=c, lw=0.6, label=n)
    ax[0].step(sims["PID"]["t"], sims["PID"]["r"], "k--", where="post", lw=1, label="referencia")
    ax[0].set_ylabel("θ [grados]"); ax[1].set_ylabel("u [duty]"); ax[2].set_ylabel("e [grados]")
    ax[2].set_xlabel("t [s]"); ax[0].legend(loc="lower center", ncol=4)
    ax[0].set_title("Secuencia de escalones: LQI frente al PID (simulación no lineal)")
    for a in ax: a.grid(True)
    fig.tight_layout(); fig.savefig(FIGS / "lqr_01_escalones.png", dpi=150)

    # 2) perturbacion de par en 90 grados (los mismos pulsos que simulacion_escalones.m)
    pert = lambda t: 3e-3 * ((8 < t < 11) - (18 < t < 21)) + 3e-3 * (28 < t < 28.3)
    fig, ax = plt.subplots(2, 1, figsize=(12, 6), sharex=True)
    print("\nPerturbacion de par en 90°: desviacion maxima |θ - 90| tras t = 5 s")
    for (n, ley), c in zip((("PID", ley_pid()), ("LQI programado", ley_lqi(tabla))), ("tab:gray", "tab:red")):
        s = simular(ley, lambda t: 90, 36, pert=pert)
        print(f"  {n:16s} {np.max(np.abs(s['th'][s['t'] > 5] - 90)):5.2f}°")
        ax[0].plot(s["t"], s["y"], color=c, lw=0.9, label=n)
        ax[1].plot(s["t"], s["u"], color=c, lw=0.6, label=n)
    ax[0].axhline(90, color="k", ls="--"); ax[0].set_ylabel("θ [grados]"); ax[1].set_ylabel("u [duty]")
    ax[1].set_xlabel("t [s]"); ax[0].legend(); ax[0].set_title("Rechazo de perturbación de par en 90°")
    for a in ax: a.grid(True)
    fig.tight_layout(); fig.savefig(FIGS / "lqr_02_perturbacion.png", dpi=150)

    # 3) robustez: los casos de simulacion_escalones.m, ahora hasta 150 grados
    ref_r, t_r = escalera([45, 90, 105, 120, 135, 150, 135, 120, 105, 90, 45], [10] * 11)
    casos = [({}, "nominal"), (dict(m_extra=3.34e-3, r_extra=0.065), "moneda 3.34 g a 65 mm"),
             (dict(fI=P["I_cad"] / P["I"]), "I del CAD (+16 %)"), (dict(fKa=0.8), "Ka - 20 %")]
    print("\nRobustez (secuencia hasta 150°): Mp max [%], ts max [s], |ess| max [°]")
    fig, ax = plt.subplots(len(casos), 1, figsize=(12, 11), sharex=True)
    for a, (opc, nombre) in zip(ax, casos):
        linea = f"  {nombre:24s}"
        for (n, ley), c in zip((("PID", ley_pid()), ("LQI programado", ley_lqi(tabla)),
                                ("LQI K de 90°", ley_lqi(k90))), ("tab:gray", "tab:red", "tab:blue")):
            s = simular(ley, ref_r, t_r, **opc)
            m = metricas(s)
            linea += f" | {n}: {max(f['Mp'] for f in m):5.1f} {max(f['ts'] for f in m):6.2f} " \
                     f"{max(abs(f['ess']) for f in m):5.2f}"
            a.plot(s["t"], s["y"], color=c, lw=0.8, label=n)
        print(linea)
        a.step(s["t"], s["r"], "k--", where="post", lw=0.8); a.set_ylabel("θ [grados]"); a.set_title(nombre)
        a.grid(True)
    ax[0].legend(loc="lower center", ncol=3); ax[-1].set_xlabel("t [s]")
    fig.tight_layout(); fig.savefig(FIGS / "lqr_03_robustez.png", dpi=150)

    # 4) ganancias programadas
    th = np.array(sorted(tabla))
    K = np.radians(np.array([tabla[t] for t in th]))
    fig, ax = plt.subplots(figsize=(8, 4.5))
    for i, (nombre, c) in enumerate(zip(("Kθ [duty/°]", "Kω [duty/(°/s)]", "Kz [duty/(°·s)]"),
                                        ("tab:red", "tab:blue", "tab:green"))):
        ax.plot(th, K[:, i], "o-", color=c, label=nombre)
    ax.set_xlabel("ángulo de diseño θ₀ [grados]"); ax.legend(); ax.grid(True)
    ax.set_title("Ganancias del LQI programadas por ángulo")
    fig.tight_layout(); fig.savefig(FIGS / "lqr_04_ganancias.png", dpi=150)
    print("\n-> figuras/lqr_0*.png")


if __name__ == "__main__":
    main()
