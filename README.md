# AeroPéndulo

Proyecto de Técnicas de Control (UNAL 2022888, prof. Jorge Sofrony), 2026-II. Brazo con propulsor:
el empuje `F(u)` de una hélice a distancia `R` del pivote levanta el brazo contra su peso, y el objetivo
es controlar el ángulo del brazo.

    I·θ¨ = F(u)·R − m·g·d·sin θ − b·θ˙        θ = 0 colgado, 90° horizontal, 180° arriba

Por encima de 90° la planta es inestable (péndulo invertido) y la hélice solo empuja en un sentido.

**Integrantes:** Janpier Sebastián Zúñiga Ramos, Isaac Jordán Oviedo, Luis Felipe Vargas Bernal y
Jesús Manuel Aragón.

## Hardware

| Elemento | Conexión |
|---|---|
| ESP32 | lazo de control cada 10 ms, USB a 115200 baud |
| Motor DC con hélice | GPIO25, PWM 20 kHz, 8 bits (`u` de 0 a 255) |
| Encoder AS5600 (θ) | I2C en 0x36 (SDA 21, SCL 22); `control-pid` y `TDC` lo leen por su salida analógica en GPIO32 |
| MPU6050 (ω) | I2C en 0x68 (SDA 21, SCL 22), giroscopio a ±2000 °/s |

Saturación del actuador: `U_MAX = 255`. El ángulo se toma como cero con el brazo colgado y quieto al
encender el ESP32 (comando `Z` para recapturarlo).

## Planta identificada

| Parámetro | Valor | Origen |
|---|---|---|
| m, d, R | 31.7 g, 24.5 mm, 130.7 mm | pesado y CAD |
| mgd/I | 93.8 s⁻² | oscilaciones libres |
| b/I | 0.90 s⁻¹ | oscilaciones libres |
| F(u) | parábola en u (F(255) ≈ 0.19 N) | barrido de duty con masa conocida |
| u₀(90°) | 78 | equilibrio en la horizontal |

Detalle en `control/README.md` y `Modelo_Espacio_Estados.md`. A 65 mm del pivote se pueden agregar como
máximo unos 28 g antes de que el motor no sostenga el brazo en 90°.

## Controladores

Cada controlador parte del anterior:

| Controlador | Realimenta | Qué agrega | Firmware |
|---|---|---|---|
| PID | θ | Kp 1, Ki 1, Kd 0.2, β = 0, anti-windup por integración condicional | `control-pid` |
| LQR | [θ − r, ω] | velocidad medida, prealimentación `u0(r)` y ganancias programadas con la referencia | `control-lqr` |
| H∞ | [ξ, θ − r, ω] | integral del error y diseño contra la peor perturbación en la entrada (γ = 1.2 γ_min), anti-windup | `control-hinf` |
| MRAC indirecto | [θ − r, ω] | modelo de referencia = lazo cerrado del LQR, estimación en línea de la planta con modificación σ y ganancias recalculadas | `control-unificado` |
| MRAC directo | [θ − r, ω] | LQR más ganancias adaptadas directamente por Lyapunov | `control-mrac` |

`control-unificado` reúne PID, H∞ y MRAC indirecto y permite cambiar de controlador en marcha.

## Resultados (simulación no lineal con saturación y ruido de sensores)

| | PID | LQR | H∞ | MRAC ind. |
|---|---|---|---|---|
| Asentamiento medio en escalones [s] | 3.6 | 0.5 | 1.3 | 0.5 |
| Sobrepico máximo [%] | 46 | 6 | 18 | 6 |
| Caída al agregar 3 g a 65 mm [°] | 18.8 | 13.8 | 4.2 | 5.3 |
| Error final con los 3 g [°] | 0.04 | 13.7 | 0.04 | 0.49 |

- El LQR, sin integrador, no corrige un cambio de masa; el H∞ es el mejor compromiso.
- El MRAC indirecto se comporta como el LQR con la planta nominal y estima el cambio de masa, pero la
  modificación σ deja un error de ganancia que no llega a cero.
- Sin anti-windup, sostener el brazo unos segundos y soltarlo lo voltea, con cualquier saturación.
- En el banco solo está validado el PID (escalones de 45° a 135° con error final menor a 0.4°).

El análisis completo está en `informe/main.pdf`.

## Estructura

    firmware/
      control-unificado/   PID, H∞ y MRAC indirecto con cambio en marcha (C pid|hinf|mrac)
      control-pid/         PID con secuencia de escalones (AS5600 analógico en GPIO32) + MPU6050
      control-lqr/         LQR con ganancias programadas
      control-hinf/        H∞ por realimentación de estado con integrador
      control-mrac/        MRAC directo sobre el LQR
      TDC/                 primer firmware: solo lectura de AS5600 y MPU6050
      prueba-as5600-i2c/   diagnóstico del AS5600 y del MPU6050 por I2C
      prueba-d34/          lectura de la salida analógica del AS5600 (motor apagado)
      prueba-encoder/      prueba del encoder
      prueba-motor/        prueba rápida del motor
    control/               identificación, diseño, simulación y figuras (MATLAB y Python)
    procesamiento/         monitores, captura y datos/ (CSV de los ensayos del banco)
    informe/               informe de la entrega 2 (LaTeX IEEEtran: main.tex, main.pdf y figuras/)
                           y guion de la exposición con la demostración (guion_exposicion.md)
    modelado/              CAD del brazo (FreeCAD/STEP) y scripts de exportación y render
    Modelo_Espacio_Estados.md   EDO, linealización, función de transferencia y espacio de estados
    Jysu/                  pruebas del LQR en MATLAB
    docs/                  notas del proyecto (montaje del vault de Obsidian, ver abajo)
    tools/, montar-docs.sh, fstab-docs.sh   montaje de docs/ y hook pre-commit que lo protege

### control/

**Planta y PID**

    parametros.m                 parámetros identificados de la planta y del PID
    identificar_planta.m         identificación con los registros de procesamiento/datos
    diseno_pid.m                 diseño del PID por lugar de las raíces
    simular_pid.m                simulación discreta del PID como corre en el ESP32
    simulacion_escalones.m       secuencia de escalones del firmware sobre la planta no lineal
    bode_planta.m                Bode de la planta linealizada en varios ángulos
    graficar_experimento.m       gráficas y métricas de los ensayos de banco del PID
    comparar_ensayos.m           repetibilidad entre ensayos
    metricas_escalones.m         métricas por escalón
    crear_simulink.m             construye aeropendulo_pid.slx

**LQR, H∞ y MRAC**

    diseno_lqr.m                 LQR programado          -> lqr_ganancias.mat
    parametros_lqr.m, crear_simulink_lqr.m    aeropendulo_lqr.slx
    lqr/                         la misma síntesis del LQR en Python
    diseno_hinf.m                H∞ por estado           -> hinf_ganancias.mat
    diseno_mrac.m                MRAC directo            -> mrac_ganancias.mat
    diseno_mrac_indirecto.m      MRAC indirecto sobre el LQR, efecto de σ y mrac_ind.h del firmware
    mrac_ind_parametros.m        sintonía del MRAC indirecto (Γ, σ, zona muerta, cotas)

**Comparación (entrega 2)**

    comparar_controladores.m     PID, LQR, H∞ y MRAC: error y control, cambio de masa
    analisis_saturacion.m        sin saturación, saturación 255 y 102: escalón grande y windup con y sin anti-windup
    sim_aeropendulo.m            simulación no lineal del lazo (saturación, ruido y cuantización, masa en marcha)
    ctrl_pid.m, ctrl_lqr.m, ctrl_hinf.m, ctrl_mrac_ind.m    leyes de control iguales a las del firmware
    empuje.m, inv_empuje.m       empuje identificado F(u) y su inversa
    graficar_banco.m             gráficas de un ensayo de banco (θ y referencia, error, u con saturación)
    resultados_*.txt             salidas numéricas de cada script; figuras en figuras/

Para regenerar todo: `diseno_lqr`, `diseno_hinf`, `diseno_mrac_indirecto`, `comparar_controladores` y
`analisis_saturacion`, en ese orden.

### procesamiento/

    monitor.py                   monitor del firmware unificado: comandos por terminal y gráficas en vivo
    monitor_pid.py, monitor_lqr.py    monitores en vivo de control-pid y control-lqr
    monitor_encoder.py           lectura del AS5600 en reposo
    capturar_pid.py, mover.py    captura de ensayos y movimiento a un ángulo con control-pid
    leer_puerto.py               terminal serie simple con comandos
    panel.html                   panel en el navegador (Web Serial, Chrome o Chromium)
    registrar_angulo.py, registrar_serial.py, cargar_angulo.m    registro de los primeros ensayos
    datos/                       CSV de los ensayos (datos/descartados/ tiene los ensayos malos)

Los scripts de Python necesitan `pyserial` y `matplotlib`.

## Uso del firmware unificado

Compilar y subir con la fuente del motor apagada y el brazo colgando quieto (al encender captura el cero):

    cd firmware/control-unificado && pio run -t upload

Monitor con gráficas en vivo y comandos por terminal:

    python3 procesamiento/monitor.py

| Comando | Acción |
|---|---|
| `C pid` / `C hinf` / `C mrac` | cambia de controlador (también en marcha, sin salto en u) |
| `R <grados>` | arranca con referencia fija |
| `T <grados>` | cambia la referencia en marcha |
| `S` | secuencia de escalones 45 → 135 → 45 |
| `P` | para el motor |
| `Z` | recaptura el cero (en reposo) |
| `G <escala>` | escala las ganancias del H∞ |
| `A` | reinicia las estimaciones del MRAC |
| `?` | estado y ganancias |

Cada corrida se guarda en `procesamiento/datos/unificado_AAAAMMDD_HHMMSS.csv` y se grafica con
`graficar_banco('procesamiento/datos/unificado_....csv')` en MATLAB.

El firmware corta el motor si θ pasa de 190°.

## Requisitos

- PlatformIO (o arduino-cli con el núcleo esp32 3.x) para los firmwares.
- MATLAB con Control System Toolbox (Simulink para los `.slx`).
- Python 3 con `pyserial`, `numpy` y `matplotlib`.

## docs/

`docs/` es un montaje de la carpeta del proyecto en el vault de Obsidian, que es la fuente de las notas.
Se monta con `./montar-docs.sh` (o de forma permanente con `sudo ./fstab-docs.sh`), y
`tools/pre-commit-docs.sh` impide commitear el borrado de `docs/` cuando el montaje no está activo.
