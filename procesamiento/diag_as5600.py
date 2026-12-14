"""Corre la matriz de pruebas del AS5600 contra firmware/diag-as5600 y resume cada caso.

    python diag_as5600.py [/dev/ttyUSB0] [segundos_por_caso]

Cada muestra trae tres lecturas seguidas de RAW ANGLE (r1, r2, r3) y una de ANGLE.
Con el péndulo quieto: 'malas' = lecturas a más de 8 cuentas de la moda;
'r1≠r2≠r3' = muestras cuyas tres lecturas no coinciden entre sí (separadas ~100 µs).
"""
import sys
import time
from collections import Counter

import serial

PUERTO = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
SEG = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
UMBRAL = 8

# (nombre, comandos)
CASOS = [
    ("400k base", ["F400", "X0", "D0", "T10000"]),
    ("100k base", ["F100", "X0", "D0", "T10000"]),
    ("400k + regs extra", ["F400", "X1", "D0", "T10000"]),
    ("400k bytes separados", ["F400", "X0", "D1", "T10000"]),
    ("400k a 1 kHz", ["F400", "X0", "D0", "T1000"]),
    ("400k a 20 Hz", ["F400", "X0", "D0", "T50000"]),
    ("400k SF=2x", ["F400", "T10000", "W0x0300"]),
    ("400k SF=2x FTH=6", ["F400", "T10000", "W0x1B00"]),
    ("400k CONF original", ["F400", "T10000", "W0x0000"]),
]


def cmd(s, c):
    s.write((c + "\n").encode())
    time.sleep(0.05)


def capturar(s, seg):
    s.reset_input_buffer()
    cmd(s, "G1")
    filas, conf, fin = [], None, time.time() + seg
    while time.time() < fin:
        l = s.readline().decode(errors="ignore").strip()
        if l.startswith("#conf"):
            conf = l
            continue
        p = l.split(",")
        if len(p) == 5:
            try:
                filas.append(tuple(int(x) for x in p))
            except ValueError:
                pass
    cmd(s, "G0")
    time.sleep(0.1)
    s.reset_input_buffer()
    return filas, conf


def dist(a, b):
    d = abs(a - b) % 4096
    return min(d, 4096 - d)


def resumen(nombre, filas):
    if not filas:
        print(f"{nombre:24s} sin datos")
        return
    todas = [r for f in filas for r in f[1:4] if r >= 0]
    moda = Counter(todas).most_common(1)[0][0]
    malas = sum(dist(r, moda) > UMBRAL for r in todas)
    desac = sum(max(dist(f[1], f[2]), dist(f[2], f[3]), dist(f[1], f[3])) > UMBRAL for f in filas)
    ang = [f[4] for f in filas if f[4] >= 0]
    moda_a = Counter(ang).most_common(1)[0][0] if ang else -1
    malas_a = sum(dist(a, moda_a) > UMBRAL for a in ang)
    err = sum(r < 0 for f in filas for r in f[1:5])
    niveles = Counter(todas).most_common(6)
    print(f"{nombre:24s} n={len(filas):5d}  moda={moda}  malas={100*malas/len(todas):5.1f}%  "
          f"r1≠r2≠r3={100*desac/len(filas):5.1f}%  ANGLE malas={100*malas_a/max(1,len(ang)):5.1f}%  errI2C={err}")
    print(f"{'':24s} niveles: " + "  ".join(f"{v}×{n}" for v, n in niveles))
    return filas


def main():
    s = serial.Serial(PUERTO, 921600, timeout=0.2)
    time.sleep(2.0)  # reset al abrir
    s.reset_input_buffer()
    cmd(s, "K")
    print(s.read(400).decode(errors="ignore").strip())
    for nombre, cmds in CASOS:
        for c in cmds:
            cmd(s, c)
        filas, _ = capturar(s, SEG)
        resumen(nombre, filas)
        # patrón de una racha: primeras muestras con desacuerdo
        ej = [f[1:4] for f in filas if max(dist(f[1], f[2]), dist(f[2], f[3])) > UMBRAL][:3]
        if ej:
            print(f"{'':24s} ejemplos r1,r2,r3: {ej}")
    s.close()


if __name__ == "__main__":
    main()
