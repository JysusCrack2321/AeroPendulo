#!/usr/bin/env python3
"""Lee el puerto serie de la ESP32 y deja escribir comandos (S, R 90, T 120, P, Z, G 0.7, ?).

Uso: python3 leer_puerto.py [puerto] [baudios]    (por defecto busca ttyUSB/ttyACM, 115200)
Salir con Ctrl+C.
"""
import glob
import sys
import threading

import serial


def buscar_puerto():
    puertos = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    if not puertos:
        sys.exit("No hay ESP32 conectada (no existe /dev/ttyUSB* ni /dev/ttyACM*)")
    return puertos[0]


def enviar(ser):
    for linea in sys.stdin:
        ser.write((linea.strip() + "\n").encode())


def main():
    puerto = sys.argv[1] if len(sys.argv) > 1 else buscar_puerto()
    baudios = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
    ser = serial.Serial(puerto, baudios, timeout=0.2)
    print(f"--- {puerto} a {baudios} (Ctrl+C para salir) ---")
    threading.Thread(target=enviar, args=(ser,), daemon=True).start()
    try:
        while True:
            linea = ser.readline()
            if linea:
                print(linea.decode(errors="replace").rstrip(), flush=True)
    except KeyboardInterrupt:
        pass
    except serial.SerialException:
        print("--- puerto perdido: ESP32 desconectada u otro programa (monitor de pio) lo está usando ---")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
