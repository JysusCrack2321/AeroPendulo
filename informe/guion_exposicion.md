# Guion de exposición — AeroPéndulo, entrega 2

15 minutos, con demostración en físico. El profe no lee código: todo se cuenta con gráficas y con el brazo.
Informe: [`main.pdf`](main.pdf).

> [!TIP]
> **La idea que hay que repetir**
> **Todo es una cadena.** PID (solo ángulo) → LQR (ángulo + velocidad de la IMU) → H∞ (el LQR con integrador, diseñado contra la peor perturbación) y MRAC indirecto (el LQR que se reajusta solo estimando la planta).

## Reparto del tiempo

| Min | Bloque | Qué se muestra |
|---|---|---|
| 0–1 | Planta y problema | Brazo en la mesa, Fig. 1 (cadena) |
| 1–2:30 | Modelo y saturación | Ecuación del péndulo, saturación 255 |
| 2:30–3:30 | PID → LQR | Fig. 2 (PID en banco) y por qué falta la velocidad |
| 3:30–5 | H∞ | Fig. 3: ganancias y robustez |
| 5–6:30 | MRAC indirecto y σ | Fig. 4 (con y sin σ) |
| 6:30–7:30 | Saturación y windup | Fig. 6 y Tabla I |
| 7:30–8:30 | Robustez: cambio de masa (simulación) | Fig. 7 y Tabla II |
| 8:30–10 | **Resultados en el banco** | **Fig. 8** (los tres controladores en el brazo real) |
| 10–14 | **Demostración en físico** | Cambio de referencia, cambio de controlador, cambio de masa |
| 14–15 | Conclusiones | Las del informe + lo que mostró el banco |

> [!TIP]
> **Si el tiempo aprieta**
> Lo que más se puede comprimir es el bloque 6 (saturación y windup): basta con la frase «sin anti-windup el brazo da la vuelta; con 255 el anti-windup salva al H∞ pero no al PID». Lo que **no** se recorta es la Fig. 8 ni la demo: es lo que el profe quiere ver.

## Qué decir en cada bloque

### 1. Planta y problema (1 min)
- Brazo con hélice; θ = 0 colgado, 90° horizontal, 180° arriba.
- Por encima de 90° es inestable, como un péndulo invertido; la hélice solo empuja hacia un lado.
- Medimos θ con el AS5600 y ω con el giroscopio del MPU6050. ESP32 a 10 ms.

### 2. Modelo y saturación (1 min 30)
- $I\ddot\theta = F(u)R - mgd\sin\theta - b\dot\theta$. El peso cambia con el ángulo → ganancias programadas con la referencia.
- **Saturación 0–255.** En 90° el equilibrio necesita 78: quedan 177 para corregir. Masa extra máxima ~28 g a 65 mm. En las primeras pruebas se usó 102 (40 %) por seguridad: con eso la masa máxima era solo ~4 g.
- La simulación es el modelo no lineal con saturación, ruido y cuantización de los sensores.
- Frase para el profe: *«Si la simulación sale perfecta, algo está mal»*: los errores de centésimas de la simulación no se esperan en el banco (fricción seca, roces, montaje); la simulación sirve para comparar los controladores entre sí. **Y se confirmó:** en el banco los errores son de décimas de grado y aparecen oscilaciones cerca de la vertical (bloque 8).

### 3. PID → LQR (1 min)
- PID Kp 1, Ki 1, Kd 0.2, β = 0, anti-windup. Funciona en banco de 20° a 150° (Fig. 2 del 6 nov y Fig. 8 del 12 dic); por encima de ~145–150° se acaba su margen.
- Limitaciones: lento (todo viene del integrador) y solo mide el ángulo.
- El LQR agrega **ω medida** (en vez de derivar el ángulo) y **u0(r)** que sostiene el peso. Pero **sin integrador**: si cambia la masa, queda error (13.7° en simulación).

### 4. H∞ (1 min 30)
- Mismo estado del LQR **más la integral del error**: [ξ, θ−r, ω] → controla posición y velocidad.
- Se diseña contra la **peor perturbación en la entrada** (un cambio de masa es eso): juego de suma cero, Riccati con peso −γ²; γ = 1.2 γ_min.
- Si γ → ∞ se vuelve el LQR con integrador → continuidad.
- Resultado: rechaza 10 duty de perturbación con 0.4° de error (el LQR, 10.8°); estable en las 16 combinaciones de parámetros. Con +3 g cae solo 4.2° y vuelve a la referencia.

### 5. MRAC indirecto y σ (1 min 30)
- **Modelo de referencia = lazo cerrado del LQR.** El MRAC quiere que el brazo se comporte como el LQR con la planta nominal.
- **Indirecto:** estima en línea los parámetros de la planta (empuje, peso, fricción, sesgo) y con ellos **recalcula las ganancias** para que A − BK = A_m. Con la planta nominal son exactamente las del LQR → «un LQR que se reajusta solo».
- **σ:** la ley de Lyapunov pura no garantiza que los parámetros estimados queden acotados (con ruido pueden derivar). σ lo garantiza, **pero el error de ganancia no se hace cero** → queda error estacionario (con +3 g, 0.5°; ρ1 estimado 0.92, real 0.87). *Esto es lo que dijo el profe que pasaría.*
- Usa la u **aplicada** en el estimador → la estimación vale aunque haya saturación; y no adapta la ganancia del actuador mientras satura (el «anti-windup» del adaptativo).

### 6. Saturación y windup (1 min)
- Prueba: sostener el brazo 6 s y soltarlo.
- **Escalón grande 30 → 135 sin saturación / 255 / 102:** el PID nunca pasa de 82 (no le afecta); LQR y MRAC piden 264 (con 102 tardan un poco más); el H∞ pide 532 y la saturación incluso le quita sobrepico. La saturación casi no cambia los escalones.
- **Windup (brazo sostenido a mano en 45° durante 6 s, referencia 90°, y se suelta):**
  - Sin anti-windup el integrador se infla y al soltar **el brazo da la vuelta completa**, con cualquier saturación e incluso sin saturación.
  - Con anti-windup (integración condicional): con 102 ambos vuelven con 4°; con 255 el H∞ vuelve con 47° pero **el PID da la vuelta**: su integrador se congela en ~300 y el equilibrio pide ~170. Más saturación = más carga el integrador antes de congelarse → conviene además acotar el integrador a [0, 255].

### 7. Robustez en simulación (1 min) — Fig. 7 y Tabla II

| | PID | LQR | H∞ | MRAC |
|---|---|---|---|---|
| Caída con +3 g | 18.8° | 13.8° | **4.2°** | 5.3° |
| Error final con +3 g | 0.04° | 13.7° | **0.04°** | 0.49° |

- H∞ = mejor compromiso. MRAC = mejora mucho al LQR (13.7° → 0.5°) pero **no anula el error**: σ deja un error de ganancia y no hay integrador.

### 8. Resultados en el banco (1 min 30) — Fig. 8
Los tres controladores en el brazo real, con el mismo firmware (uno por ensayo, escalones suavizados desde el panel).

| | Rango que siguió | Sobrepico | Error final | Qué pasó al final |
|---|---|---|---|---|
| **H∞** | 40° → 160° | ≤ 1,2° | ≤ 0,6° | Nada: llega a 160° estable |
| **PID** | 20° → 150° | ≤ 3,5° | ≤ 1,7° | A 160° se va de largo; el firmware corta en 190° |
| **MRAC** | 5° → 112° | ≤ 1,5° | ≤ 0,7° | Hacia 119° oscila cada vez más y termina en 137° |

Qué decir:
- **El orden de la simulación se cumple:** el H∞ es el más preciso y el que llega más alto; el PID es el más lento y el que menos rango tiene.
- **El MRAC hace lo que el profe esperaba:** bien mientras sus estimaciones son buenas, frágil cuando no. En ese ensayo empezó con las estimaciones lejos de los nominales (ρ̂₁ = 0,40, en su cota inferior; ρ̂₂ = 0,61; las dos deberían estar en 1) y durante el ensayo volvieron despacio hacia ellos (0,91 y 0,96). Con estimaciones malas recalcula ganancias que no son las de diseño, y el margen se agota antes, justo donde la planta es más inestable. Decirlo como **explicación probable**, no como causa comprobada.
- **Nunca se llegó a la saturación** (máximo 123 de 255): los escalones de banco no la exigen; la saturación importa en las perturbaciones grandes y en el windup (bloque 6).
- Si preguntan por el cambio de masa en el banco: estos ensayos son solo de referencia; la masa se muestra en vivo en la demo.

### 9. Demostración (4 min) — ver checklist abajo
Orden: PID → cambio de referencia → H∞ en marcha → cambio de masa → bajar a 90° → MRAC (reiniciado) → volver a H∞ → parar.

### 10. Conclusiones (1 min)
1. El LQR es el puente: añade velocidad y prealimentación, pero sin integrador no aguanta cambios de modelo.
2. H∞ es el mejor compromiso: integrador + diseño de peor caso.
3. MRAC indirecto se comporta como el LQR con la planta nominal e identifica el cambio de masa, pero no anula el error: σ acota las estimaciones a costa de un error de ganancia que no se hace cero.
4. La saturación casi no cambia los escalones, pero sin anti-windup cualquier perturbación grande voltea el brazo (incluso sin saturación); con 255 el anti-windup salva al H∞ pero no al PID.
5. El banco confirma el orden: H∞ de 40° a 160° con error de décimas; el PID no pasa de 150°; el MRAC funciona hasta 112° y se vuelve frágil cuando sus estimaciones están lejos de la planta real.

## Checklist de la demostración

**Antes de llegar (casa o laboratorio):**
- [x] Flashear `firmware/control-unificado` (fuente del motor apagada al subir el código). *Hecho: los ensayos del 12 dic se hicieron con él.*
- [x] Probar los tres controladores con el brazo (Fig. 8).
- [ ] Ensayar la demo completa una vez, en el orden de abajo, con la masa.
- [ ] Tener a mano la masa de ~3 g (tuerca/arandelas) y cinta para pegarla a 65 mm del pivote.

**En la presentación:**
1. Brazo colgando quieto → encender la ESP32 (captura el cero). Si dudan, `Z`.
2. Abrir el monitor: `python3 procesamiento/monitor.py`. Es el que muestra las ρ̂ del MRAC en el 4.º panel; el `panel.html` (el que se usó el 12 dic) no las muestra.
3. `C pid` → `R 90` (arranca en 90°). Señalar error y u con la línea de saturación.
4. **Cambio de referencia por CMD:** `T 120`, luego `T 45`, luego `T 90`. Con el PID no pasar de 140°.
5. **Cambio de controlador en marcha:** `C hinf` (no salta: arranca desde la u que había). `T 120` → más rápido que el PID.
6. **Robusto → cambio de masa:** con H∞ en 120°, pegar los 3 g. Mostrar la caída corta y que vuelve a 120.
7. Con la masa puesta, **bajar primero a 90° con el H∞** (`T 90`): el MRAC se volvió frágil por encima de 112° en el banco.
8. `A` (reinicia las ρ̂ a los nominales) → `C mrac`. Mostrar cómo cambian las ρ̂ (estimaciones) y que el error baja pero no llega a cero. Explicar con el bloque 5 (σ). **No subirle la referencia por encima de ~105°.**
9. Volver a `C hinf` → `T 45` → `P`. Quitar la masa.
- Cada corrida se guarda sola en `procesamiento/datos/unificado_*.csv` → luego `graficar_banco` en MATLAB para meter la figura de banco al informe.

> [!WARNING]
> **Seguridad**
> - Si algo se descontrola: `P` (o Ctrl+C en el monitor manda `P`). El firmware corta solo si θ pasa de 190°.
> - Si el **MRAC empieza a oscilar**, no hace falta parar: `C hinf` lo recoge sin salto (arranca desde la u que había). Queda bien en la demo: muestra el cambio de controlador en marcha y la robustez del H∞ a la vez.
> - Con el PID, no pedir más de ~140°: en el banco a 160° se fue de largo.
> - No pasar de ~28 g a 65 mm: el motor no lo sostiene en 90°.

## Preguntas probables

- **¿Por qué el MRAC no anula el error?** Por σ: la fuga empuja los parámetros a los nominales, así que el error de estimación nunca llega a cero; y no hay integrador que lo compense.
- **¿Por qué el MRAC oscila en el banco por encima de 112°?** Sus ganancias salen de las estimaciones; en ese ensayo arrancaron lejos de la planta real (ρ̂₁ = 0,40) y convergieron despacio. Con ganancias mal calculadas cerca de la zona inestable el margen se acaba. Es la fragilidad típica del adaptativo; el H∞ no tiene ese problema porque sus ganancias no dependen de estimaciones.
- **¿Por qué el PID no llega a 160°?** Solo realimenta el ángulo y todo el equilibrio sale del integrador, que es lento; por encima de ~145–150° la planta es tan inestable que no alcanza a reaccionar. El H∞ sí llega porque mide la velocidad y tiene prealimentación.
- **¿Nunca saturó en el banco?** No, el máximo fue 123 de 255: los escalones no lo exigen. La saturación se nota en las perturbaciones grandes y en el windup (Fig. 6).
- **¿Por qué no quitar σ?** Sin σ el error residual baja (0.8° frente a 1.2° en el ensayo largo), pero se pierde la garantía de que las estimaciones queden acotadas.
- **¿Directo o indirecto?** Indirecto: estimamos parámetros de la planta y de ahí calculamos el controlador. El directo ajustaría las ganancias del controlador sin pasar por la planta.
- **¿Qué tiene que ver el H∞ con el LQR?** Misma estructura de estado y mismos pesos de Bryson; el H∞ agrega el integrador y el jugador adversario (la perturbación). Con γ → ∞ vuelve a ser LQR con integrador.
- **¿Centro de masa?** Bajarlo reduce mgd/I: aleja el polo inestable y baja el empuje de equilibrio (más margen frente a la saturación).
- **¿Stiction?** Con integrador el error termina venciendo la fricción seca (a veces con un saltico); sin integrador queda un error pequeño; el sesgo del MRAC absorbe solo la parte constante.
