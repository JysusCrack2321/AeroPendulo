#!/usr/bin/env python3
"""Monitor en tiempo real del firmware control-lqr: encoder, IMU y partes de la señal de control del LQR.

Uso:
    ./monitor_lqr.py               # graba lo que corra en datos/lqr_monitor_AAAAMMDD_HHMMSS.csv
    ./monitor_lqr.py --sin-grabar
    ./monitor_lqr.py --sin-graficas   # sin la ventana de graficas en vivo

Comandos (Enter despues de cada uno):
    <grados>   referencia nueva, de 0 a 160 (la primera arranca el control)
    s          secuencia de escalones
    p          apaga el motor
    z          cero del encoder y de la IMU (motor apagado, brazo colgando quieto)
    q          apaga el motor y sale (Ctrl+C hace lo mismo)
"""
from __future__ import annotations

import argparse
import collections
import curses
import datetime as dt
import multiprocessing as mp
import queue
import re
import threading
import time
from pathlib import Path

import serial

from registrar_serial import elegir_puerto

REPOSO = re.compile(r"#reposo theta=(\S+) adc=(\d+) mv=(\d+)(?: imu=(\S+) omega=(\S+))?")
UMAX = re.compile(r"u_?max=([\d.]+)", re.IGNORECASE)
CAMPOS = ["t_ms", "ref", "theta", "u", "p", "i", "d", "theta_imu", "omega_imu"]
VENTANA_S = 20.0


def numero(texto: str | None) -> float:
    try:
        return float(texto)
    except (TypeError, ValueError):
        return float("nan")


def graficas(cola: mp.Queue) -> None:
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    claves = ["t", "ref", "theta", "theta_imu", "omega_imu", "omega_enc", "u", "p", "i", "d"]
    buf = {k: collections.deque(maxlen=int(VENTANA_S * 100)) for k in claves}
    t0 = time.monotonic()
    umax = [255.0]
    # derivada del encoder sobre 5 muestras (50 ms en control): con 0.4 grados de ruido, una sola da +-50 grados/s
    hist: collections.deque[tuple[float, float]] = collections.deque(maxlen=6)

    fig, (ax_th, ax_w, ax_u, ax_pid) = plt.subplots(4, 1, sharex=True, figsize=(10, 10))
    fig.canvas.manager.set_window_title("AeroPendulo LQR en vivo")
    l_ref, = ax_th.plot([], [], "k--", lw=1.2, label="referencia")
    l_th, = ax_th.plot([], [], color="tab:red", lw=1.2, label="encoder")
    l_imu, = ax_th.plot([], [], color="tab:blue", lw=1, alpha=0.8, label="IMU")
    ax_th.set_ylabel("θ [°]"); ax_th.legend(loc="upper left"); ax_th.grid(True)
    l_wenc, = ax_w.plot([], [], color="tab:red", lw=1, label="encoder (derivada)")
    l_wimu, = ax_w.plot([], [], color="tab:blue", lw=1, alpha=0.8, label="IMU")
    ax_w.set_ylabel("ω [°/s]"); ax_w.legend(loc="upper left"); ax_w.grid(True)
    l_u, = ax_u.plot([], [], color="tab:green", lw=1.2, label="u")
    l_sat = ax_u.axhline(umax[0], color="tab:red", ls=":", label="saturación")
    ax_u.set_ylabel("señal de control u [duty]"); ax_u.legend(loc="upper left"); ax_u.grid(True)
    ax_u.secondary_yaxis("right", functions=(lambda x: x * 100 / 255, lambda x: x * 255 / 100)).set_ylabel("PWM [%]")
    l_p, = ax_pid.plot([], [], lw=1, label="u0")
    l_i, = ax_pid.plot([], [], lw=1, label="-Kθ·(θ-r)")
    l_d, = ax_pid.plot([], [], lw=1, label="-Kω·ω")
    ax_pid.set_ylabel("acción [duty]"); ax_pid.set_xlabel("t [s]")
    ax_pid.legend(loc="upper left"); ax_pid.grid(True)
    lineas = [(l_ref, "ref"), (l_th, "theta"), (l_imu, "theta_imu"), (l_wenc, "omega_enc"), (l_wimu, "omega_imu"), (l_u, "u"), (l_p, "p"), (l_i, "i"), (l_d, "d")]
    titulo = fig.suptitle("")

    def actualizar(_):
        while True:
            try:
                m = cola.get_nowait()
            except queue.Empty:
                break
            if m is None:
                plt.close(fig)
                return []
            if "etiquetas" in m:
                for linea, texto in zip((l_p, l_i, l_d), m["etiquetas"]):
                    linea.set_label(texto)
                ax_pid.legend(loc="upper left")
                fig.canvas.manager.set_window_title("AeroPendulo LQR en vivo")
                continue
            if "umax" in m:
                umax[0] = m["umax"]
                l_sat.set_ydata([umax[0], umax[0]])
                continue
            tb = m["t_ms"] / 1000 if m.get("t_ms", float("nan")) == m.get("t_ms") else m["t"]
            if hist and tb <= hist[-1][0]:
                hist.clear()
            hist.append((tb, m.get("theta", float("nan"))))
            m["omega_enc"] = (hist[-1][1] - hist[0][1]) / (hist[-1][0] - hist[0][0]) if len(hist) > 1 else float("nan")
            for k in claves:
                buf[k].append(m.get(k, float("nan")))
        if not buf["t"]:
            return []
        t = [x - t0 for x in buf["t"]]
        for linea, k in lineas:
            linea.set_data(t, list(buf[k]))
        fin = t[-1]
        for ax in (ax_th, ax_w, ax_u, ax_pid):
            ax.relim()
            ax.autoscale_view(scalex=False)
        ax_u.set_ylim(-5, umax[0] + 15)
        ax_pid.set_xlim(max(0.0, fin - VENTANA_S), max(VENTANA_S, fin))
        ultimo = {k: buf[k][-1] for k in claves}
        titulo.set_text(f"t {fin:6.1f} s   ref {ultimo['ref']:6.1f}°   θ {ultimo['theta']:7.2f}°   "
                        f"IMU {ultimo['theta_imu']:7.2f}°   ω {ultimo['omega_imu']:7.1f}°/s   u {ultimo['u']:4.0f} / {umax[0]:.0f}")
        return []

    _anim = FuncAnimation(fig, actualizar, interval=50, cache_frame_data=False)
    fig.tight_layout()
    plt.show()


class Planta:
    def __init__(self, puerto: str, grabar: bool, graficar: bool):
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = puerto, 115200, 0.1
        self.ser.dtr = self.ser.rts = False   # no reiniciar el ESP32 al abrir
        self.ser.open()
        self.dato: dict[str, float] = {}
        self.activo = False
        self.mensajes: collections.deque[str] = collections.deque(maxlen=6)
        self.cabecera: list[str] = []
        self.columnas = ",".join(CAMPOS)
        self.filas: list[str] = []
        self.grabar = grabar
        self.n = 0
        self.umax = 255.0
        self.lqr = True
        self.cola: mp.Queue | None = None
        self.proc: mp.Process | None = None
        if graficar:
            self.cola = mp.Queue()
            self.proc = mp.Process(target=graficas, args=(self.cola,), daemon=True)
            self.proc.start()
        self.parar = threading.Event()
        self.hilo = threading.Thread(target=self._leer, daemon=True)
        self.hilo.start()

    def _graficar(self, d: dict[str, float]):
        if self.proc is not None and self.proc.is_alive():
            self.cola.put({"t": time.monotonic(), **d})

    def _leer(self):
        while not self.parar.is_set():
            try:
                linea = self.ser.readline().decode("utf-8", "replace")
            except (serial.SerialException, TypeError, OSError):
                self.mensajes.append("puerto cerrado")
                break
            # al reiniciarse el ESP32 llegan bytes basura (incluido \0), que curses no puede pintar
            linea = "".join(ch for ch in linea if ch.isprintable()).strip()
            if not linea:
                continue
            m = REPOSO.match(linea)
            if m:
                self.activo = False
                th, adc, mv, imu, om = m.groups()
                self.dato = {"theta": numero(th), "adc": numero(adc), "mv": numero(mv),
                             "theta_imu": numero(imu), "omega_imu": numero(om)}
                self._graficar(self.dato)
            elif linea.startswith("t_ms"):
                self.columnas = linea
            elif linea[0].isdigit() or linea[0] == "-":
                valores = linea.split(",")
                self.dato = {k: numero(v) for k, v in zip(self.columnas.split(","), valores)}
                if "k_th" in self.dato:
                    # LQR: u = u0 - Kth (theta - r) - Kw omega; el firmware manda Kth e y Kw omega
                    if not self.lqr:
                        self.lqr = True
                        if self.proc is not None and self.proc.is_alive():
                            self.cola.put({"etiquetas": ["u0", "-Kθ·(θ-r)", "-Kω·ω"]})
                    self.dato["p"] = self.dato["u0"]
                    self.dato["i"] = -self.dato["k_th"]
                    self.dato["d"] = -self.dato["k_w"]
                self.activo = True
                self.n += 1
                self._graficar(self.dato)
                if self.grabar:
                    self.filas.append(linea)
            else:
                if linea.startswith("#K"):
                    self.cabecera = [linea]
                    m = UMAX.search(linea)
                    if m:
                        self.umax = float(m.group(1))
                        if self.proc is not None and self.proc.is_alive():
                            self.cola.put({"umax": self.umax})
                elif linea.startswith("#FIN"):
                    self.activo = False
                self.mensajes.append(linea)

    def enviar(self, texto: str):
        self.ser.write(f"{texto}\n".encode())

    def cerrar(self):
        self.enviar("P")
        time.sleep(0.3)
        self.parar.set()
        self.ser.close()
        if self.proc is not None and self.proc.is_alive():
            self.cola.put(None)
            self.proc.join(timeout=2)


def fmt(d: dict[str, float], clave: str, ancho: int = 8, dec: int = 2) -> str:
    v = d.get(clave, float("nan"))
    return f"{v:{ancho}.{dec}f}" if v == v else f"{'--':>{ancho}}"


def pintar(pant, planta: Planta, entrada: str):
    pant.erase()
    alto, ancho = pant.getmaxyx()
    d = planta.dato
    filas = [f"AeroPendulo {'LQR' if planta.lqr else 'PID'}   {'CONTROL' if planta.activo else 'motor apagado'}   muestras: {planta.n}", ""]
    if planta.activo:
        e = d.get("ref", float("nan")) - d.get("theta", float("nan"))
        dif = d.get("theta_imu", float("nan")) - d.get("theta", float("nan"))
        filas += [
            f"  t          {d.get('t_ms', float('nan')) / 1000:8.2f} s",
            f"  ref        {fmt(d, 'ref')} °",
            f"  theta enc  {fmt(d, 'theta')} °      error {e:8.2f} °",
            f"  theta IMU  {fmt(d, 'theta_imu')} °      IMU-enc {dif:6.2f} °",
            f"  omega IMU  {fmt(d, 'omega_imu', dec=1)} °/s",
            "",
            (f"  u0 {fmt(d, 'p', dec=1)}   -Kθ·e {fmt(d, 'i', dec=1)}   -Kω·ω {fmt(d, 'd', dec=1)}   ->  u {fmt(d, 'u', 4, 0)} / {planta.umax:.0f}"
             if planta.lqr else
             f"  P {fmt(d, 'p', dec=1)}   I {fmt(d, 'i', dec=1)}   D {fmt(d, 'd', dec=1)}   ->  u {fmt(d, 'u', 4, 0)} / {planta.umax:.0f}"),
        ]
        u = d.get("u", 0.0)
        if u == u:
            barra = max(0, ancho - 8)
            llenas = int(round(barra * min(max(u, 0.0), planta.umax) / planta.umax))
            filas.append("  [" + "#" * llenas + " " * (barra - llenas) + "]")
    else:
        dif = d.get("theta_imu", float("nan")) - d.get("theta", float("nan"))
        filas += [
            f"  theta enc  {fmt(d, 'theta')} °      adc {fmt(d, 'adc', 5, 0)}   {fmt(d, 'mv', 5, 0)} mV",
            f"  theta IMU  {fmt(d, 'theta_imu')} °      IMU-enc {dif:6.2f} °",
            f"  omega IMU  {fmt(d, 'omega_imu', dec=1)} °/s",
        ]
    filas += ["", "mensajes:"] + [f"  {m}" for m in planta.mensajes]
    for y, texto in enumerate(filas[: alto - 2]):
        pant.addnstr(y, 0, texto, ancho - 1)
    pant.addnstr(alto - 2, 0, "<grados> 0-160 | s secuencia | p apagar | z cero | q salir", ancho - 1)
    pant.addnstr(alto - 1, 0, "> " + entrada, ancho - 1)
    pant.refresh()


def bucle(pant, planta: Planta):
    curses.curs_set(1)
    pant.nodelay(True)
    entrada = ""
    planta.enviar("?")
    while True:
        pintar(pant, planta, entrada)
        tecla = pant.getch()
        if tecla == -1:
            time.sleep(0.05)
            continue
        if tecla in (curses.KEY_ENTER, 10, 13):
            cmd, entrada = entrada.strip().lower(), ""
            if cmd == "q":
                return
            elif cmd == "p":
                planta.enviar("P")
            elif cmd == "s":
                planta.enviar("S")
            elif cmd == "z":
                if planta.activo:
                    planta.mensajes.append("primero apaga el motor (p) y deja el brazo colgando quieto")
                else:
                    planta.enviar("Z")
            elif cmd:
                try:
                    g = float(cmd.replace(",", "."))
                except ValueError:
                    planta.mensajes.append(f"no entendi '{cmd}'")
                    continue
                if 0 <= g <= 160:
                    planta.enviar(f"T {g}")
                else:
                    planta.mensajes.append("fuera de rango: 0 a 160 grados")
        elif tecla in (curses.KEY_BACKSPACE, 127, 8):
            entrada = entrada[:-1]
        elif 32 <= tecla < 127:
            entrada += chr(tecla)


def main() -> None:
    ap = argparse.ArgumentParser(description="monitor en tiempo real del LQR del aeropendulo")
    ap.add_argument("-p", "--puerto")
    ap.add_argument("--sin-grabar", action="store_true")
    ap.add_argument("--sin-graficas", action="store_true")
    args = ap.parse_args()

    planta = Planta(elegir_puerto(args.puerto), not args.sin_grabar, not args.sin_graficas)
    try:
        curses.wrapper(bucle, planta)
    except KeyboardInterrupt:
        pass
    finally:
        planta.cerrar()
        print("motor apagado.")

    if planta.filas:
        sello = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        salida = Path(__file__).parent / "datos" / f"{'lqr' if planta.lqr else 'pid'}_monitor_{sello}.csv"
        salida.write_text("\n".join(planta.cabecera + [planta.columnas] + planta.filas) + "\n", encoding="utf-8")
        print(f"{len(planta.filas)} muestras -> {salida}")


if __name__ == "__main__":
    main()
