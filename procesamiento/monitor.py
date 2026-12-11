#!/usr/bin/env python3
"""Monitor del firmware control-unificado: comandos por terminal y gráficas en vivo.

Uso: monitor.py [puerto] [--ventana 30] [--sin-graficas]
Comandos (se escriben y Enter): C pid | C hinf | C mrac, R <grados>, T <grados>, S, P, Z, G <escala>, A, ?
Cada corrida (#INICIO ... #FIN) se guarda en datos/unificado_AAAAMMDD_HHMMSS.csv.
"""
import argparse
import glob
import multiprocessing as mp
import queue
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import serial

U_MAX = 255.0
NOMBRES = ['PID', 'H∞', 'MRAC ind.']
COLORES = ['#1f77b4', '#d95319', '#77ac30']
DATOS = Path(__file__).resolve().parent / 'datos'


def graficas(cola, ventana):
    import matplotlib
    import matplotlib.pyplot as plt

    matplotlib.rcParams['toolbar'] = 'None'
    n = int(ventana / 0.01)
    t, r, y, e, u, ul, c = (deque(maxlen=n) for _ in range(7))
    x = [deque(maxlen=n) for _ in range(4)]
    fig, ax = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
    fig.canvas.manager.set_window_title('AeroPéndulo: monitor')
    lr, = ax[0].plot([], [], 'k--', lw=1, label='referencia')
    ly, = ax[0].plot([], [], lw=1.4, label='θ')
    le, = ax[1].plot([], [], lw=1.1, color='#c0392b')
    lu, = ax[2].plot([], [], lw=1.1, label='u aplicada')
    lul, = ax[2].plot([], [], lw=0.8, alpha=0.5, label='u sin saturar')
    ax[2].axhline(U_MAX, color='r', ls='--', lw=1)
    ax[2].axhline(0, color='r', ls='--', lw=1)
    lx = [ax[3].plot([], [], lw=1)[0] for _ in range(4)]
    ax[0].set_ylabel('θ [°]')
    ax[1].set_ylabel('e = r − θ [°]')
    ax[2].set_ylabel('u [duty]')
    ax[3].set_xlabel('t [s]')
    ax[0].legend(loc='upper left')
    ax[2].legend(loc='upper left')
    for a in ax:
        a.grid(alpha=0.3)
    etiquetas = [['P', 'I', 'D', ''], ['u0', '−Ki·ξ', '−Kθ·e', '−Kω·ω'], ['θm (modelo)', 'ρ1', 'ρ2', 'ρ4']]
    titulo = fig.suptitle('')
    plt.ion()
    plt.show()
    actual = -1
    while plt.fignum_exists(fig.number):
        nuevo = False
        try:
            while True:
                fila = cola.get_nowait()
                if fila is None:
                    for d in (t, r, y, e, u, ul, c, *x):
                        d.clear()
                    continue
                t.append(fila[0]); r.append(fila[1]); y.append(fila[2]); e.append(fila[1] - fila[2])
                u.append(fila[3]); ul.append(fila[4]); c.append(fila[5])
                for i in range(4):
                    x[i].append(fila[7 + i])
                nuevo = True
        except queue.Empty:
            pass
        if nuevo and t:
            k = int(c[-1])
            if k != actual:
                actual = k
                ly.set_color(COLORES[k])
                for i, l in enumerate(lx):
                    l.set_label(etiquetas[k][i])
                    l.set_visible(bool(etiquetas[k][i]))
                ax[3].legend(loc='upper left')
                ax[3].set_ylabel('términos' if k < 2 else 'MRAC')
            titulo.set_text(f'Controlador: {NOMBRES[k]}   ref = {r[-1]:.0f}°   θ = {y[-1]:.1f}°   e = {e[-1]:+.2f}°   u = {u[-1]:.0f}')
            lr.set_data(t, r); ly.set_data(t, y); le.set_data(t, e); lu.set_data(t, u); lul.set_data(t, ul)
            for i in range(4):
                lx[i].set_data(t, x[i])
            for a in ax:
                a.relim(); a.autoscale_view()
            ax[2].set_ylim(-10, 270)
            ax[1].set_ylim(max(-30, min(e) - 1), min(30, max(e) + 1))
        plt.pause(0.05)


def buscar_puerto():
    puertos = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
    if not puertos:
        sys.exit('No hay ESP32 conectada (no existe /dev/ttyUSB* ni /dev/ttyACM*)')
    return puertos[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('puerto', nargs='?')
    ap.add_argument('--ventana', type=float, default=30.0, help='segundos visibles en las gráficas')
    ap.add_argument('--sin-graficas', action='store_true')
    a = ap.parse_args()
    ser = serial.Serial(a.puerto or buscar_puerto(), 115200, timeout=0.2)
    cola = mp.Queue()
    if not a.sin_graficas:
        mp.Process(target=graficas, args=(cola, a.ventana), daemon=True).start()

    def enviar():
        for linea in sys.stdin:
            ser.write((linea.strip() + '\n').encode())

    threading.Thread(target=enviar, daemon=True).start()
    print('Comandos: C pid|hinf|mrac, R <g>, T <g>, S, P, Z, G <escala>, A, ?   (Ctrl+C sale)')
    archivo = None
    DATOS.mkdir(exist_ok=True)
    try:
        while True:
            crudo = ser.readline().decode(errors='replace').strip()
            if not crudo:
                continue
            if crudo.startswith('#'):
                if not crudo.startswith('#reposo') or time.time() % 2 < 0.25:
                    print(crudo, flush=True)
                if crudo.startswith('#INICIO'):
                    nombre = DATOS / f'unificado_{datetime.now():%Y%m%d_%H%M%S}.csv'
                    archivo = open(nombre, 'w')
                    print(f'  guardando {nombre.name}')
                    cola.put(None)
                elif crudo.startswith('#FIN') and archivo:
                    archivo.close()
                    archivo = None
                elif archivo and (crudo.startswith('#ctrl') or crudo.startswith('#ref')):
                    archivo.write(crudo + '\n')
                continue
            if crudo.startswith('t_ms'):
                if archivo:
                    archivo.write(crudo + '\n')
                continue
            partes = crudo.split(',')
            if len(partes) != 11:
                continue
            try:
                fila = [float(v) for v in partes]
            except ValueError:
                continue
            fila[0] /= 1000.0
            if archivo:
                archivo.write(crudo + '\n')
            cola.put(fila)
    except KeyboardInterrupt:
        ser.write(b'P\n')
    finally:
        if archivo:
            archivo.close()
        ser.close()


if __name__ == '__main__':
    main()
