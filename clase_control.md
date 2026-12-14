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
