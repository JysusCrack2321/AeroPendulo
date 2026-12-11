# AeroPéndulo

Proyecto de Técnicas de Control (UNAL 2022888). Brazo con propulsor: el empuje `F(u)`
a distancia `R` del pivote genera el par de control y el peso actúa en el centro de masa.

    I·θ¨ = F(u)·R − m·g·d·sin θ − b·θ˙        θ = 0 colgado, 90° horizontal, 180° arriba

ESP32 con motor en GPIO25 (PWM 20 kHz, 8 bits), encoder AS5600 por I2C (θ) y MPU6050 por
I2C a ±2000 °/s (ω). Lazo de control cada 10 ms. Saturación del actuador: `U_MAX = 255`.

## Controladores

Cada controlador parte del anterior:

| Controlador | Realimenta | Qué agrega |
|---|---|---|
| PID | θ | Kp 1, Ki 1, Kd 0.2, β = 0, anti-windup por integración condicional |
| LQR | [θ − r, ω] | velocidad medida, prealimentación `u0(r)` y ganancias programadas con la referencia |
| H∞ | [ξ, θ − r, ω] | integral del error y diseño contra la peor perturbación en la entrada |
| MRAC indirecto | [θ − r, ω] | modelo de referencia = lazo cerrado del LQR, estimación en línea de la planta con modificación σ y ganancias recalculadas |

## Estructura

    firmware/control-unificado/  PID, H∞ y MRAC indirecto en un solo firmware, con cambio en marcha
    firmware/control-pid/        PID con secuencia de escalones
    firmware/control-lqr/        LQR con ganancias programadas
    firmware/control-hinf/       H∞ por realimentación de estado con integrador
    firmware/control-mrac/       MRAC directo sobre el LQR
    firmware/TDC/, prueba-*      lectura de sensores y pruebas del motor y del encoder
    control/                     identificación, diseño, simulación y figuras (MATLAB)
    procesamiento/               monitores, captura y datos/ (CSV de los ensayos)
    docs/                        notas del proyecto (enlace al vault de Obsidian)
    informe/                     informe de la entrega 2 (LaTeX IEEEtran: main.tex, main.pdf y figuras/)

### control/ (MATLAB)

    parametros.m                 parámetros identificados de la planta y del PID
    diseno_lqr.m                 LQR programado          -> lqr_ganancias.mat
    diseno_hinf.m                H∞ por estado           -> hinf_ganancias.mat
    diseno_mrac.m                MRAC directo            -> mrac_ganancias.mat
    diseno_mrac_indirecto.m      MRAC indirecto sobre el LQR, efecto de σ y mrac_ind.h del firmware
    comparar_controladores.m     PID, LQR, H∞ y MRAC: error y control, cambio de masa
    analisis_saturacion.m        sin saturación, saturación 255 y 102: escalón grande y windup con y sin anti-windup
    empuje.m, inv_empuje.m       empuje identificado F(u) y su inversa
    sim_aeropendulo.m            simulación no lineal del lazo (saturación, ruido y cuantización, masa en marcha)
    ctrl_pid.m, ctrl_lqr.m, ctrl_hinf.m, ctrl_mrac_ind.m    leyes de control iguales a las del firmware
    graficar_banco.m             gráficas de un ensayo de banco (θ y referencia, error, u con saturación)

## Uso del firmware unificado

Compilar y subir con la fuente del motor apagada y el brazo colgando quieto (al encender
captura el cero):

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

Cada corrida se guarda en `procesamiento/datos/unificado_AAAAMMDD_HHMMSS.csv` y se grafica
con `graficar_banco('procesamiento/datos/unificado_....csv')` en MATLAB.

Sin el MPU6050 solo funciona el PID. El firmware corta el motor si θ pasa de 190°. A 65 mm
del pivote se pueden agregar como máximo unos 28 g antes de que el motor no sostenga el brazo
en 90°.
