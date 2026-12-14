# Clase paso a paso — AeroPéndulo

---

## Donde vamos hasta ahora

### 1. El punto de operación y el modelo lineal
Alrededor de un ángulo deseado $r = \theta_0$, el punto de operación es $(\theta_0,\ \omega_0 = 0,\ u_0(r))$, donde $u_0(r)$ es el PWM de equilibrio que compensa la gravedad:

$$F(u_0(r))\,R = mgd\sin(r)$$

Las variables del sistema linealizado son las desviaciones respecto a ese punto:

$$x = \begin{bmatrix} x_1 \\ x_2 \end{bmatrix} = \begin{bmatrix} \theta - r \\ \omega \end{bmatrix}, \qquad \Delta u = u - u_0(r)$$

$$\begin{bmatrix} \dot{x}_1 \\ \dot{x}_2 \end{bmatrix} = \begin{bmatrix} 0 & 1 \\ -\dfrac{mgd}{I}\cos(r) & -\dfrac{b}{I} \end{bmatrix} \begin{bmatrix} \theta - r \\ \omega \end{bmatrix} + \begin{bmatrix} 0 \\ \dfrac{F'(u_0(r))\,R}{I}\cdot\dfrac{180}{\pi} \end{bmatrix} \Delta u$$

### 2. Realimentación de estados pura (LQR)
La forma más directa de controlar este sistema es medir ambos estados y multiplicarlos por dos ganancias $K_\theta$ y $K_\omega$:

$$\Delta u = -K_\theta(\theta - r) - K_\omega\,\omega$$

Sumando el punto de operación $u_0(r)$, la entrada total al motor es:

$$u = u_0(r) - K_\theta(\theta - r) - K_\omega\,\omega$$

---

### 3. ¿Cómo diseña LQR las ganancias $K_\theta$ y $K_\omega$?

LQR busca las ganancias $K = \begin{bmatrix} K_\theta & K_\omega \end{bmatrix}$ que llevan $x \to 0$ minimizando un **costo** $J$ que equilibra dos cosas opuestas: **error pequeño** vs. **poco esfuerzo de motor ($\Delta u$)**:

$$J = \int_{0}^{\infty} \left( x^T Q\,x + R\,\Delta u^2 \right) dt$$

Escrito término a término con nuestras variables físicas:

$$J = \int_{0}^{\infty} \left( q_1 (\theta - r)^2 + q_2\,\omega^2 + R\,\Delta u^2 \right) dt$$

- **$Q = \begin{bmatrix} q_1 & 0 \\ 0 & q_2 \end{bmatrix}$** penaliza qué tanto te molesta tener error de ángulo y velocidad:
  - **$q_1 = \dfrac{1}{\theta_{\max}^2} = \dfrac{1}{10^2} = 0.01$** es el peso del error de ángulo $(\theta - r)^2$. Entre más grande es $q_1$, más rápido y agresivo intenta corregir el ángulo (sube $K_\theta$).
  - **$q_2 = \dfrac{1}{\omega_{\max}^2} = \dfrac{1}{90^2}$** es el peso de la velocidad $\omega^2$ (amortigua para que no se pase ni oscile).
- **$R = \dfrac{1}{u_{\max}^2} = \dfrac{1}{10^2} = 0.01$** penaliza qué tanto te molesta gastar PWM extra ($\Delta u$).

#### ¿Cómo se escogen $Q$ y $R$? (Regla de Bryson)
Para no probar números a ciegas, cada variable se divide entre su máximo tolerable al cuadrado. En `diseno_lqr.m` se usó $\theta_{\max} = 10^\circ$, $\omega_{\max} = 90\ \text{°/s}$ y $u_{\max} = 10\ \text{duty}$:

$$Q = \begin{bmatrix} \dfrac{1}{\theta_{\max}^2} & 0 \\ 0 & \dfrac{1}{\omega_{\max}^2} \end{bmatrix} = \begin{bmatrix} \dfrac{1}{10^2} & 0 \\ 0 & \dfrac{1}{90^2} \end{bmatrix}, \qquad R = \dfrac{1}{u_{\max}^2} = \dfrac{1}{10^2}$$

#### ¿Cómo salen los números $K_\theta$ y $K_\omega$?
Para cada ángulo $r$, con $A(r)$, $B(r)$, $Q$ y $R$, MATLAB resuelve la ecuación de Riccati del LQR (`lqr(A, B, Q, R)` en continuo o `dlqr(Ad, Bd, Q, R)` en discreto) y entrega la ganancia óptima que minimiza $J$:

$$K(r) = \begin{bmatrix} K_\theta(r) & K_\omega(r) \end{bmatrix}$$

#### En MATLAB son literalmente 3 líneas:
```matlab
Q = diag([1/10^2, 1/90^2]);   % pesos sobre [error de ángulo, velocidad]
R = 1/10^2;                   % peso sobre [PWM extra]
K = lqr(A, B, Q, R);          % (o dlqr(Ad, Bd, Q, R) en discreto)
```
La función `lqr` / `dlqr` resuelve la ecuación de Riccati por dentro y te entrega directo `K = [K_th, K_w]`.

> **¿Cuándo se usa $J$?** Solo **una vez en MATLAB al diseñar** (offline, dentro de `lqr`/`dlqr`), para calcular los números de la tabla. Ni en Simulink ni en el ESP32 se vuelve a calcular $J$: allá solo se usan las ganancias $K_\theta, K_\omega$ que ya quedaron guardadas.

#### ¿Por qué se calcula $K$ para cada ángulo (y no uno solo)?
Porque tanto $A(r)$ como $B(r)$ cambian con el ángulo $r$:
- En $A(r)$ está $-\dfrac{mgd}{I}\cos(r)$ (en $0^\circ$ es $+1$, en $90^\circ$ es $0$, en $150^\circ$ es $-0.866$).
- En $B(r)$ está $F'(u_0(r))$ (la fuerza de la hélice es cuadrática, así que su pendiente cambia con el PWM).

Como la planta cambia con el ángulo, se corre `lqr` / `dlqr` en **10 ángulos** ($\theta_0 = 30^\circ, 45^\circ, 60^\circ, 75^\circ, 90^\circ, 105^\circ, 120^\circ, 135^\circ, 150^\circ, 160^\circ$) y en Simulink/ESP32 se interpola $K(r)$ según la referencia $r$ (*gain scheduling*).

#### Tablas que usa el controlador en tiempo real
El controlador recibe la referencia absoluta **$r$** en grados (no tiene nada restado, porque $r$ **es** el punto de operación $\theta_0 = r$) y consulta **3 tablas** en **LQR** (o **4** en **H∞**):
1. **$u_0(r)$:** PWM de equilibrio para sostener el brazo en $r$.
2. **$K_\theta(r)$:** ganancia para el error de posición $(\theta - r)$.
3. **$K_\omega(r)$:** ganancia para la velocidad angular $\omega$.
*(En H∞ se suma la 4.ª tabla: $K_i(r)$ para la integral del error).*

![Esquema Simulink con tablas 1-D Lookup](diagrama_simulink_gain_scheduling.svg)

---

### 4. ¿Cómo se modeló el empuje $F(u)$?
**Sí, cuadráticamente** (ajuste de 2.º grado en `parametros.m` a partir de las mediciones en el banco):

$$F(u) = \max\!\left(c_1 u^2 + c_2 u + c_3,\ 0\right)$$

con los coeficientes:
- $c_1 = -6.268\times 10^{-7}\ \text{N/duty}^2$
- $c_2 = 9.799\times 10^{-4}\ \text{N/duty}$
- $c_3 = -1.451\times 10^{-2}\ \text{N}$ (produce la zona muerta inicial: debajo de $\sim 15\text{ duty}$ el empuje es $0\text{ N}$)

Por ser cuadrática, su pendiente cambia con el punto de equilibrio $u_0$:

$$F'(u_0) = 2c_1 u_0 + c_2$$

#### De dónde salió ese ajuste cuadrático ([identificar_planta.m](file:///home/jysusman/Proyectos/AeroPendulo/control/identificar_planta.m#L27-L38))
Con los datos del ensayo con peso extra (`mgd2`), despejó el empuje $F = \dfrac{mgd_2\sin(\phi - \text{cero})}{R}$ para `U >= 40` y probó **dos ajustes**:
- Lineal (`polyfit(..., 1)`): $K_a = 8.044\times 10^{-4}\ \text{N/duty}$, $F_0 = -4.730\times 10^{-3}\ \text{N}$.
- Cuadrático (`polyfit(..., 2)`): `p.Fcuad = [-6.268e-7, 9.799e-4, -1.451e-2]`, que es el que terminó usando en Simulink, LQR, H∞ y MRAC porque sigue mejor la curvatura real de la hélice.

*(Nota de unidades: $F(u)$ está en fuerza $[\text{N}]$; el **torque** motor en $[\text{N}\cdot\text{m}]$ es $\tau(u) = F(u)\,R$, donde $R = 0.1307\ \text{m}$ es el brazo del pivote al motor. Por eso en Simulink el bloque `Empuje F(u)` pasa por la ganancia `R` antes de entrar al sumador de pares).*

---

### 5. ¿Por qué $u_0$ recibe $r$, y qué hace particular a H∞ frente a LQR?

#### ¿Por qué $u_0$ recibe $r$?
Porque el par que hace la gravedad es $mgd\sin(r)$ y cambia con el ángulo: sostener el brazo a $30^\circ$ cuesta menos PWM (`~46 duty`) que sostenerlo horizontal a $90^\circ$ (`~78 duty`), y a $150^\circ$ vuelve a bajar (`~46 duty`). Entonces $u_0(r)$ le da al motor exactamente el PWM base que necesita en el ángulo $r$ al que quieres llegar.

#### ¿Qué hace particular a H∞ frente a LQR?
Mientras **LQR** diseña $K$ asumiendo un modelo perfecto sin perturbaciones, **H∞** cambia dos cosas:

1. **Agrega el integrador $K_i \int(\theta - r)\,dt$:**
   Elimina el error en estado estacionario si cambia la masa del brazo, baja la batería o $u_0(r)$ tiene error (algo que el LQR puro no corrige).
   *Ejemplo:* pides $90^\circ$ y le pones una moneda al brazo, así que ahora necesita `86 duty` en vez de `u0(90°) = 78.25 duty`.
   - En **LQR puro**, si llegara a $90^\circ$ ($\theta - r = 0,\ \omega = 0$), solo mandaría `78.25 duty` y el brazo caería hasta quedarse atascado unos grados abajo (error estacionario permanente).
   - En **H∞**, mientras esté debajo de $90^\circ$ ($\theta - r < 0$), la integral $\int(\theta - r)\,dt$ va creciendo (en negativo) y el término $-K_i \int(\theta - r)\,dt$ va **sumando PWM** hasta completar los `86 duty` y llevarlo a $90^\circ$ exactos; ahí el error se hace $0$ y la integral se queda quieta sosteniendo esos `+8 duty` extra.
2. **Diseña para el peor caso (en lugar del caso ideal):**
   En vez de minimizar solo el costo ideal $J$, H∞ mete una perturbación desconocida $d$ (ráfaga, cambio de masa, error de modelo) y busca $[K_i, K_\theta, K_\omega]$ para que el **peor efecto posible** de esa perturbación sobre $(\text{integral},\ \text{error},\ \omega,\ \Delta u)$ sea lo más pequeño posible (menor que $\gamma$).

#### ¿Dónde y cómo queda agregada esa integral?

1. **En la fórmula de $u$ (lo que entra al motor):** se suma como un término más junto a los del LQR:
   $$u = u_0(r) - K_i(r)\,x_i - K_\theta(r)\,(\theta - r) - K_\omega(r)\,\omega, \qquad \text{con } x_i = \int (\theta - r)\,dt$$

2. **En las matrices de estado (para poder calcular $K_i, K_\theta, K_\omega$ en MATLAB):** se agrega la ecuación $\dot{x}_i = \theta - r$ como **primera fila** encima de $A$ y $B$:
   $$\begin{bmatrix} \dot{x}_i \\ \dot{\theta} \\ \dot{\omega} \end{bmatrix} = \begin{bmatrix} 0 & 1 & 0 \\ 0 & 0 & 1 \\ 0 & -\dfrac{mgd}{I}\cos(r) & -\dfrac{b}{I} \end{bmatrix} \begin{bmatrix} x_i \\ \theta - r \\ \omega \end{bmatrix} + \begin{bmatrix} 0 \\ 0 \\ \dfrac{F'(u_0)R}{I}\cdot\dfrac{180}{\pi} \end{bmatrix} \Delta u$$

3. **En Simulink (`aeropendulo_hinf.slx`):** dentro del bloque `Hinf`, la señal $e = \theta - r$ pasa por un integrador discreto (`xi`, que va sumando `Ts * e`), se multiplica por la tabla `Ki(r)`, y entra con signo `−` al mismo sumador donde ya entraban `u0(r)`, `Kth*e` y `Kw*omega`.

![Esquema Simulink H∞ con integrador](diagrama_simulink_hinf.svg)

---

### 6. ¿Cómo se encuentran $K_i$, $K_\theta$ y $K_\omega$ en H∞?

Se parte exactamente de la misma idea de pesos de LQR (regla de Bryson), pero ahora con el sistema aumentado de **3 estados** $(A_{\text{aug}}, B_{\text{aug}})$:

1. **Pesos (misma regla de Bryson que en LQR, sumando $\xi_{\max}$ y $d_{\max}$):**
   $$Q_{\text{aug}} = \begin{bmatrix} \dfrac{1}{\xi_{\max}^2} & 0 & 0 \\ 0 & \dfrac{1}{\theta_{\max}^2} & 0 \\ 0 & 0 & \dfrac{1}{\omega_{\max}^2} \end{bmatrix}, \qquad R = \dfrac{1}{u_{\max}^2}$$
   con $\xi_{\max} = 10\ \text{°s}$, $\theta_{\max} = 10^\circ$, $\omega_{\max} = 90\ \text{°/s}$, $u_{\max} = 10\ \text{duty}$ y una perturbación de entrada $d_{\max} = 10\ \text{duty}$ ($B_w = B_{\text{aug}}\,d_{\max}$).

2. **Qué cambia respecto al costo $J$ del LQR:**
   En LQR minimizabas $\int (x^T Q x + R\,\Delta u^2)\,dt$ sin perturbaciones. En H∞ entra la perturbación $d$, así que el costo incluye $- \gamma^2 d^2$:
   $$J_\gamma = \int_{0}^{\infty} \left( x_{\text{aug}}^T Q_{\text{aug}}\,x_{\text{aug}} + R\,\Delta u^2 - \gamma^2 d^2 \right) dt$$
   El número $\gamma$ mide cuánto se amplifica la perturbación en el peor caso (entre más chico $\gamma$, mejor rechaza perturbaciones).

3. **Cómo salen las 3 ganancias en MATLAB:**
   Para cada ángulo $\theta_0 \in \{30^\circ, 45^\circ, \dots, 160^\circ\}$, MATLAB hace bisección en $\gamma$ resolviendo la ecuación de Riccati (`idare` en discreto o `icare` en continuo) hasta hallar el menor $\gamma_{\min}$ válido, toma $\gamma = 1.2\,\gamma_{\min}$, y de ahí salen juntas las 3 ganancias:
   $$K(\theta_0) = \begin{bmatrix} K_i(\theta_0) & K_\theta(\theta_0) & K_\omega(\theta_0) \end{bmatrix}$$

![Planta ampliada H∞ (P - K)](diagrama_planta_ampliada_hinf.svg)

---

### 7. ¿Qué son los filtros $W_1(s)$, $W_2(s)$, $W_3(s)$ de H∞ clásico y por qué aquí no se usan así?

En muchos libros y tutoriales, H∞ se explica por **sensibilidad mixta (*mixed-sensitivity*)**, donde el controlador es una función de transferencia $K(s)$ que solo mide la salida $\theta$, y el diseñador escoge **3 filtros en frecuencia**:
- **$W_1(s)$** (sobre el error / sensibilidad $S$): un pasa-bajas con integrador para obligar a que el error en baja frecuencia sea cero.
- **$W_2(s)$** (sobre el esfuerzo de control $KS$): limita cuánto PWM gasta el motor.
- **$W_3(s)$** (sobre la salida / sensibilidad complementaria $T$): un pasa-altas para que el sistema no intente responder demasiado rápido en alta frecuencia (donde el modelo falla o hay ruido).

#### ¿Por qué en este proyecto no pusimos $W_1(s), W_2(s), W_3(s)$?
Porque aquí usamos **H∞ por realimentación de estado** (midiendo directamente $\theta$ y $\omega$), en lugar de H∞ por salida:
- El integrador $x_i$ con peso $1/\xi_{\max}$ **ya cumple el papel de $W_1(s)$** (error estacionario cero).
- El peso $1/u_{\max}$ sobre $\Delta u$ **cumple el papel de $W_2(s)$** (limitar el PWM).
- El peso $1/\omega_{\max}$ sobre la velocidad $\omega$ junto con el margen $\gamma = 1.2\,\gamma_{\min}$ **limita la agresividad en alta frecuencia** (papel similar a $W_3(s)$).

La ventaja es enorme en la práctica: en vez de programar un controlador de orden alto lleno de filtros en el ESP32, te queda simplemente una tabla de **3 ganancias** $[K_i, K_\theta, K_\omega]$.

#### ¿Qué son $S$, $KS$ y $T$?
En un lazo clásico con planta $G(s)$ y controlador $K(s)$:

- **$S(s) = \dfrac{1}{1 + G(s)K(s)}$ (Sensibilidad):** relaciona la referencia $r$ (o perturbaciones en la salida) con el **error** ($E = S\,R$). Se quiere **pequeña en baja frecuencia** para que el error sea cero (por eso se pondera con $W_1$).
- **$KS(s) = \dfrac{K(s)}{1 + G(s)K(s)}$ (Sensibilidad de control):** relaciona la referencia o ruido con el **PWM que mandas al motor** ($U = KS\,R$). Se limita para no saturar el motor ni amplificar ruido (se pondera con $W_2$).
- **$T(s) = \dfrac{G(s)K(s)}{1 + G(s)K(s)} = 1 - S(s)$ (Sensibilidad complementaria):** es el **lazo cerrado** de la referencia a la salida ($Y = T\,R$). En baja frecuencia se quiere $T \approx 1$ (seguimiento) y en **alta frecuencia pequeña** para rechazar ruido de sensores y errores de modelado (se pondera con $W_3$).

---

### 8. ¿Cómo se diseña H∞ sin pasar por LQR?

En realidad, el cálculo de H∞ **nunca usa las ganancias del LQR**:

1. **Con planta aumentada y pesos (igual que aquí, pero sin LQR):**
   - Tomas $(A(\theta_0), B(\theta_0))$ de tu modelo físico.
   - Agregas el integrador $\dot{x}_i = \theta - r$ para armar $(A_{\text{aug}}, B_{\text{aug}})$.
   - Eliges directamente tus 5 límites físicos $(\xi_{\max}, \theta_{\max}, \omega_{\max}, u_{\max}, d_{\max})$ según qué tan rápido quieres que responda y cuánto PWM toleras.
   - Corres la bisección con `icare`/`idare` y salen directo $[K_i, K_\theta, K_\omega]$, sin haber tocado LQR nunca.

2. **La otra alternativa (H∞ clásico por salida, sin realimentación de estado):**
   Si no quieres usar $\omega$ ni aumentar $(A, B)$, trabajas con la función de transferencia $G(s) = \Theta(s)/U(s)$, escoges los 3 filtros $W_1(s), W_2(s), W_3(s)$ y usas `K = mixsyn(G, W1, W2, W3)` en MATLAB; eso te da un controlador $K(s)$ que solo necesita medir $\theta$.

#### ¿Qué función de MATLAB reemplaza a `lqr()` en este H∞?
- En **LQR:** `K = lqr(A, B, Q, R)` (resuelve **1** ecuación de Riccati).
- En **H∞ por realimentación de estado:** no hay una sola función directa equivalente; se usa **`icare`** (continuo) o **`idare`** (discreto) metida en un ciclo de bisección en $\gamma$, pasándole también la matriz de perturbación $B_w$ y $-\gamma^2$:
  ```matlab
  Bt = [B_aug, B_w];
  R_hinf = blkdiag(1/u_max^2, -gamma^2);
  [~, Kt] = icare(A_aug, Bt, Q_aug, R_hinf);   % (o idare en discreto)
  K = Kt(1, :);                                % [Ki, Kth, Kw]
  ```
*(Con la Robust Control Toolbox también existe `hinfsyn`, que hace esa bisección automáticamente si le armas la planta generalizada `P`).*

---

### 9. ¿Cómo se diseñó el MRAC indirecto?

Mientras **LQR** y **H∞** usan tablas de ganancias **fijas** (calculadas con la masa e inercia nominales), **MRAC** ajusta el control **en tiempo real** mientras el péndulo vuela para compensar cambios físicos (como agregar peso, cambiar batería o error de empuje).

Se llama **indirecto** porque trabaja en **2 etapas** en cada paso de `10 ms`:
1. **Estima en línea** cómo cambiaron los parámetros físicos de la planta ($\rho_1, \rho_2, \rho_3, \rho_4$).
2. **Recalcula** $u_0$, $K_\theta$ y $K_\omega$ usando esa planta estimada para que siga comportándose como el lazo cerrado del **LQR** (que es su *modelo de referencia*).

#### Las 4 piezas del MRAC indirecto (`ctrl_mrac_ind.m` / `mrac_ind_parametros.m`)

1. **Modelo de referencia (el comportamiento ideal):**
   Es el lazo cerrado del LQR nominal:
   $$A_m(r) = A(r) - B(r)\,K_{\text{lqr}}(r)$$

2. **Planta con 4 factores adaptativos $\rho = [\rho_1, \rho_2, \rho_3, \rho_4]^T$:**
   Arrancan en $\rho_0 = [1,\ 1,\ 1,\ 0]^T$ (planta nominal sin cambios):
   $$\dot{\omega} = \rho_1\,\theta_{1,\text{nom}} F(u) - \rho_2\,\theta_{2,\text{nom}}\sin(\theta) - \rho_3\,\theta_{3,\text{nom}}\,\omega + \rho_4\,\theta_{2,\text{nom}}$$
   - **$\rho_1$:** escala de empuje / inercia ($R/I$)
   - **$\rho_2$:** escala de gravedad ($mgd/I$)
   - **$\rho_3$:** escala de fricción ($b/I$)
   - **$\rho_4$:** sesgo o perturbación constante

3. **Estimador de $\rho$ (cómo aprende en vivo):**
   Predice la velocidad $\hat{\omega}$ con la $\rho$ actual ($\dot{\hat{\omega}} = \lambda(\omega - \hat{\omega}) + \hat{\theta}^T\phi$, con $\lambda = 20\ \text{s}^{-1}$). Con el error de predicción $e_1 = \omega - \hat{\omega}$ actualiza $\rho$:
   $$\dot{\rho} = \Gamma\,(\theta_{\text{nom}} \odot \phi)\,e_1 - \sigma(\rho - \rho_0)$$
   con 4 candados prácticos para que no se descontrole con ruido real:
   - **Zona muerta:** solo adapta si $|e_1| > 3\ \text{°/s}$ (ignora ruido del giroscopio).
   - **Sin adaptar $\rho_1$ en saturación:** si $u$ llega a `0` o `255`, congela $\rho_1$.
   - **Modificación $\sigma$ ($\sigma = 0.05\ \text{s}^{-1}$):** fuga suave hacia $\rho_0$ para que $\rho$ no derive.
   - **Proyección:** mantiene $\rho \in [\rho_{\min}, \rho_{\max}]$.

4. **Recálculo de $u_0$, $K_\theta$ y $K_\omega$ (equivalencia cierta):**
   Con la $\rho$ estimada, despeja el nuevo PWM de equilibrio $u_0^{\text{est}}$ (compensando $\rho_2\sin(r) - \rho_4$) y recalcula $K_\theta^{\text{est}}, K_\omega^{\text{est}}$ para que la planta estimada tenga la misma dinámica que $A_m(r)$:
   $$u = u_0^{\text{est}}(r) - K_\theta^{\text{est}}(\theta - r) - K_\omega^{\text{est}}\,\omega$$
   *(Cuando $\rho = \rho_0$, la fórmula da exactamente las ganancias del LQR).*

![Esquema MRAC indirecto](diagrama_mrac_indirecto.svg)

#### ¿Por qué no resta $\theta - \theta_m$ (estado de la planta menos modelo de referencia)?
Porque esa resta ($\theta - \theta_m$) se usa en el **MRAC directo** (donde el error de seguimiento contra el modelo ajusta directamente las ganancias $K$).

Aquí implementamos **MRAC indirecto**:
- La adaptación usa el **error de predicción del estimador** $e_1 = \omega - \hat{\omega}$ para identificar los parámetros físicos $\rho_1\dots\rho_4$.
- Luego, con esa $\rho$ y con $A_m(r)$, recalcula $u_0, K_\theta, K_\omega$.
- El estado del modelo de referencia $(\theta_m, \omega_m)$ sí se simula en paralelo, pero solo como **referencia de monitoreo** (para graficar qué tan cerca sigue $\theta$ a $\theta_m$), no para adaptar $\rho$.

---

### 10. Número de condición (acondicionamiento)

El **número de condición** $\kappa(M)$ de una matriz $M$ mide qué tan desbalanceadas están sus escalas (razón entre su valor singular máximo y mínimo):

$$\kappa(M) = \|M\|\,\|M^{-1}\| = \frac{\sigma_{\max}(M)}{\sigma_{\min}(M)} \ge 1 \qquad (\text{en MATLAB: } \texttt{cond(M)})$$

- **Bien condicionada ($\kappa$ pequeño, cercano a $1$):** todas las direcciones tienen escalas comparables; invertir $M$ o resolver Riccati es numéricamente estable y no amplifica errores.
- **Mal condicionada ($\kappa \gg 1$, p. ej. $> 10^3$):** hay direcciones muy grandes frente a otras casi nulas; errores pequeños de medición o redondeo se amplifican al invertir o calcular ganancias.

#### En control (y en el AeroPéndulo)
- **Por qué se normaliza (regla de Bryson):** sin escalar, mezclar fuerzas en Newtons ($\sim 0.05\ \text{N}$), velocidades ($\sim 90\ \text{°/s}$) y PWM ($\sim 100$) empeora el condicionamiento. Dividir entre $\theta_{\max}, \omega_{\max}, u_{\max}$ lleva todo a escala $\sim 1$ para que `lqr` / `idare` trabajen bien acondicionados.
- **En controlabilidad (`cond(ctrb(A, B))`):** dice qué tan fácil es mover los estados con el actuador; si $\kappa$ es enorme, el sistema es controlable en teoría pero exige esfuerzos enormes en la práctica.
