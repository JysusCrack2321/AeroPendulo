# Sesión 2026-12-11: signos de la IMU, saltos del AS5600 y bus I2C

## 1. Contexto

- El repo se sincronizó con el remoto en `5a3713a`, con MRAC, informe, README, guion y panel con botones de controlador.
- La sesión anterior (2026-12-09) dejó:
  - el AS5600 pasado de la salida analógica a I2C;
  - un LQR, un H∞ con integrador y un MRAC sobre el LQR;
  - el MRAC oscilando en la planta real, con k̂ arrancando de corridas anteriores.

## 2. Signos y filtro en `control-unificado`

| Problema | Evidencia | Cambio |
|---|---|---|
| ω del giroscopio con signo contrario a dθ/dt | θ sube y ω se va a −100 °/s | Signos de la IMU corregidos juntos (giro y acelerómetro) |
| θ IMU "filtrada", con retraso de ~0,3 s respecto al encoder | El complementario mezclaba un giro con el signo al revés: salía el acelerómetro suavizado con τ ≈ 0,5 s | `FILTRO_IMU = false`: θ IMU = acelerómetro directo; el complementario queda en el código, en bypass |
| Encoder e IMU al revés del sentido físico | Iban juntos, pero hacia el lado contrario | Encoder e IMU invertidos completos |
| Sentido del encoder al llevar DIR a VCC | DIR a VCC invierte el sentido del AS5600 | `SENTIDO = 1` |

Constantes finales en `firmware/control-unificado/src/main.cpp`:

```cpp
constexpr int SENTIDO = 1;            // DIR del AS5600 a VCC
constexpr float SIGNO_ABAJO = -1.0f;
constexpr float SIGNO_AVANCE = -1.0f;
constexpr float SIGNO_GIRO = 1.0f;
constexpr float ALFA_IMU = 0.98f;
constexpr bool FILTRO_IMU = false;    // complementario en bypass
```

- El cero del encoder es relativo: se captura al encender, o con `Z` en reposo, promediando 64 lecturas.
- El control usa θ del AS5600 y ω del giroscopio.
- θ IMU se calcula también en marcha, pero no va en el CSV. Por eso el panel la muestra solo en reposo.

## 3. Saltos del AS5600

Con el péndulo quieto, la lectura saltaba entre niveles fijos separados de 30 a 47 cuentas (≈ 2,7°–4°). El tamaño del paso dependía del ángulo, por ejemplo 2007 / 2048 / 2089 / 2130.

Lo que se descartó, con datos:

| Hipótesis | Resultado |
|---|---|
| Ruido del motor | Los saltos seguían con el motor apagado |
| Velocidad del bus | Salía igual a 10 kHz, 100 kHz, 400 kHz y 1 MHz |
| Configuración del chip | `CONF = 0x0000`: SF 16x, sin histéresis, ZPOS/MPOS/MANG en 0 |
| Ruido propio del sensor | El datasheet da 0,015° RMS con SF 16x; los saltos eran más de 200 veces eso |
| Firmware | Se repetía con un código mínimo de lectura (`encoder-simple`) |

Lo que encontramos sobre el módulo:

- **R4** une GPO/PGO a GND. Con eso el chip entra en la "Programming Option B" y la salida OUT deja de ser analógica. Se quitó R4.
- **DIR** viene al aire de fábrica. Al ponerlo a GND la lectura quedó estable en ±1 cuenta (0,09°).

**Causa:** DIR al aire. Ahora se deja fijo a VCC con un puente en la placa, del pad DIR al lado de VCC de R1. En el firmware se compensa con `SENTIDO = 1`.

## 4. Caídas del bus I2C

| Síntoma | Causa | Cómo se vio |
|---|---|---|
| Bytes corruptos, lecturas 4095, sensores que dejaban de responder | Falso contacto en SDA | `prueba-lineas-i2c`: SDA perdía el pull-up de los módulos a ratos |
| AS5600 y MPU sin responder (`ack=4`) | Puente de DIR a GND tocando SCL, que es su pin vecino | SCL en 0 incluso con el pull-up interno; al corregir el puente, SCL volvió a 1 |

- Se probó con dos ESP32 distintas y se descartó la placa.
- `ack=4` de `endTransmission()` es "otro error": falla eléctrica del bus, no un NACK (que sería 2).

Pines del módulo AS5600 (fotos en `docs/imagenes/as5600-modulo*.{png,jpg}`):

| Izquierda | Derecha |
|---|---|
| VCC | DIR |
| OUT | SCL |
| GND | SDA |
| | GPO |

Conexiones a la ESP32:

| AS5600 | ESP32 | MPU6050 | ESP32 |
|---|---|---|---|
| VCC | 3V3 | VCC | 3V3 |
| GND | GND | GND | GND |
| SDA | GPIO 21 | SDA | GPIO 21 |
| SCL | GPIO 22 | SCL | GPIO 22 |
| DIR | VCC (puente en la placa) | AD0 | GND (0x68) |
| OUT, GPO | sin conectar | XDA, XCL, INT | sin conectar |

## 5. Herramientas creadas

| Archivo | Qué hace |
|---|---|
| `firmware/encoder-simple/` | Lee el AS5600 y la MPU a ~100 Hz, a 921600 baud. Muestra el estado del imán, AGC y MAG. Cambia la frecuencia I2C en marcha (`F10`/`F100`/`F400`/`F1000`), lee CONF con `K` y libera el bus al arrancar |
| `procesamiento/encoder-simple.html` | Panel de `encoder-simple`: gráficas de θ AS5600, θ del acelerómetro y gyro z; botones de frecuencia y CONF; Δθ desde una referencia; CSV |
| `firmware/prueba-lineas-i2c/` | Prueba eléctrica de SDA/SCL sin usar Wire: detecta pull-ups, líneas pegadas y cortos |
| `firmware/scan-i2c/` | Escaneo de direcciones a 100 y 400 kHz, con 9 pulsos de reloj para liberar el bus |
| `firmware/solo-encoder/`, `procesamiento/encoder.html` | Primera versión aislada del encoder, con motor a duty fijo y conteo de saltos |
| `firmware/diag-as5600/`, `procesamiento/diag_as5600.py` | Matriz de pruebas: tres lecturas seguidas, ANGLE contra RAW, frecuencias y filtros |
| `procesamiento/panel.html` | Se agregó el botón **Desconectar**, que manda `P` y libera el puerto |

## 6. Estado al cierre

- Los dos sensores responden, y el AS5600 lee estable a ±1 cuenta con el imán bien detectado (AGC ≈ 41, MAG ≈ 2115).
- La placa tiene cargado `control-unificado`.
- Hay cambios sin commit en `firmware/control-unificado/src/main.cpp` y `procesamiento/panel.html`, más los archivos nuevos de la tabla anterior.
- Siguiente paso: agregar la columna `theta_imu` al CSV de `control-unificado`, para ver θ IMU en el panel también en marcha.
