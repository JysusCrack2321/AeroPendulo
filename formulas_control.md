# Fórmulas de Control — AeroPéndulo

Documento vivo con las ecuaciones de diseño e implementación de los controladores del proyecto (**LQR**, **H∞** y **MRAC**).

---

## 1. Modelo en Variables de Estado (Linealización)

Ecuación física no lineal del péndulo:
$$I\ddot{\theta} = F(u)R - mgd\sin(\theta) - b\dot{\theta}$$

Alrededor de un punto de equilibrio $(\theta_0, \omega_0 = 0, u_0)$ con $\theta_0 = r$ y $F(u_0)R = mgd\sin(\theta_0)$, se definen el vector de estado $x$ y la desviación de entrada $\Delta u$:

$$x = \begin{bmatrix} x_1 \\ x_2 \end{bmatrix} = \begin{bmatrix} \theta - \theta_0 \\ \omega \end{bmatrix} \begin{bmatrix} \text{grados} \\ \text{grados/s} \end{bmatrix}, \qquad \Delta u = u - u_0(\theta_0) \quad [\text{duty}]$$

Con esto, el sistema linealizado $\dot{x} = A(\theta_0)\,x + B(\theta_0)\,\Delta u$ queda:

$$\begin{bmatrix} \dot{x}_1 \\ \dot{x}_2 \end{bmatrix} = \underbrace{\begin{bmatrix} 0 & 1 \\ -\dfrac{mgd}{I}\cos(\theta_0) & -\dfrac{b}{I} \end{bmatrix}}_{A(\theta_0)} \begin{bmatrix} \theta - \theta_0 \\ \omega \end{bmatrix} + \underbrace{\begin{bmatrix} 0 \\ \dfrac{F'(u_0(\theta_0))\,R}{I}\cdot\dfrac{180}{\pi} \end{bmatrix}}_{B(\theta_0)} (u - u_0(\theta_0))$$

donde:
- $\dfrac{mgd}{I} = 93.8\ \text{s}^{-2}$
- $\dfrac{b}{I} = 0.90\ \text{s}^{-1}$
- $F'(u_0) = 2c_1 u_0 + c_2$, con $F(u) = c_1 u^2 + c_2 u + c_3$
- $\dfrac{180}{\pi}$ convierte la aceleración angular de $\text{rad}/\text{s}^2$ a $\text{grados}/\text{s}^2$

---

## 2. Diseño H∞

### Qué entra a la planta (ley de control)

$$u = u_0(r) - K_i(r)\int (\theta - r)\,dt - K_\theta(r)\,(\theta - r) - K_\omega(r)\,\omega$$

donde $u_0(r)$ es el **PWM de equilibrio** (en `duty`) necesario para sostener el brazo quieto en el ángulo $r$ compensando la gravedad:

$$F(u_0(r))\,R = mgd\sin(r)$$

### Cómo salen $K_i, K_\theta, K_\omega$ para cada ángulo $\theta_0$

1. **Pesos de diseño:** $\xi_{\max}=10\ \text{°s}$, $\theta_{\max}=10^\circ$, $\omega_{\max}=90\ \text{°/s}$, $u_{\max}=10\ \text{duty}$, $d_{\max}=10\ \text{duty}$.
2. **Bisección en $\gamma$ con Riccati (`icare` / `idare`):** se busca el menor $\gamma_{\min}$ donde la ecuación de Riccati tiene solución $X \ge 0$, y se toma $\gamma = 1.2\,\gamma_{\min}$.
3. **Ganancias desde $X$:**
   $$\begin{bmatrix} K_i & K_\theta & K_\omega \end{bmatrix} = u_{\max}^2\,B_{\text{aug}}^T X$$
