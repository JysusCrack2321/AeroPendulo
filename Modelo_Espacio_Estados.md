# EDO, Linealización, Laplace y Espacio de Estados — Aeropéndulo

## 1. EDO no lineal

$$I\,\ddot{\theta} + b\,\dot{\theta} + m g d \sin\theta = T_u$$

$$\ddot{\theta} + \frac{b}{I}\,\dot{\theta} + \frac{m g d}{I}\sin\theta = \frac{1}{I}\,T_u$$

---

## 2. Linealización en $(\theta_0,\, T_{u0})$

### Punto de equilibrio ($\theta = \theta_0,\;\dot{\theta}=0,\;\ddot{\theta}=0$)

$$I(0) + b(0) + m g d \sin\theta_0 = T_{u0} \implies T_{u0} = m g d \sin\theta_0$$

### Serie de Taylor de primer orden ($\Delta\theta = \theta - \theta_0,\;\Delta T_u = T_u - T_{u0}$)

$$\sin\theta \approx \sin\theta_0 + (\cos\theta_0)\,\Delta\theta$$

$$I\,\Delta\ddot{\theta} + b\,\Delta\dot{\theta} + m g d \big(\sin\theta_0 + (\cos\theta_0)\,\Delta\theta\big) = T_{u0} + \Delta T_u$$

$$I\,\Delta\ddot{\theta} + b\,\Delta\dot{\theta} + (m g d \cos\theta_0)\,\Delta\theta = \Delta T_u$$

$$\Delta\ddot{\theta} + \frac{b}{I}\,\Delta\dot{\theta} + \left(\frac{m g d}{I}\cos\theta_0\right)\Delta\theta = \frac{1}{I}\,\Delta T_u$$

---

## 3. Transformada de Laplace (CI nulas)

$$\mathcal{L}\{\Delta\ddot{\theta}\} = s^2\,\Delta\Theta(s), \qquad \mathcal{L}\{\Delta\dot{\theta}\} = s\,\Delta\Theta(s), \qquad \mathcal{L}\{\Delta\theta\} = \Delta\Theta(s), \qquad \mathcal{L}\{\Delta T_u\} = \Delta T_u(s)$$

$$I s^2\,\Delta\Theta(s) + b s\,\Delta\Theta(s) + (m g d \cos\theta_0)\,\Delta\Theta(s) = \Delta T_u(s)$$

$$(I s^2 + b s + m g d \cos\theta_0)\,\Delta\Theta(s) = \Delta T_u(s)$$

$$G(s) = \frac{\Delta\Theta(s)}{\Delta T_u(s)} = \frac{1}{I s^2 + b s + m g d \cos\theta_0} = \frac{1/I}{s^2 + \dfrac{b}{I}s + \dfrac{m g d}{I}\cos\theta_0}$$

*(Con entrada PWM $\Delta u$, donde $\Delta T_u = F'(u_0)R\,\Delta u$ y $k(\theta_0) = \dfrac{F'(u_0)R}{I}$)*:

$$G_u(s) = \frac{\Delta\Theta(s)}{\Delta U(s)} = \frac{k(\theta_0)}{s^2 + \dfrac{b}{I}s + \dfrac{m g d}{I}\cos\theta_0}$$

---

## 4. Espacio de estados

### 4.1 Despeje de la mayor derivada

$$\Delta\ddot{\theta} = -\left(\frac{m g d}{I}\cos\theta_0\right)\Delta\theta - \left(\frac{b}{I}\right)\Delta\dot{\theta} + \left(\frac{1}{I}\right)\Delta T_u$$

### 4.2 Definición de variables de estado, entrada y salida

$$x_1 = \Delta\theta, \qquad x_2 = \Delta\dot{\theta}, \qquad u = \Delta T_u, \qquad y = \Delta\theta$$

### 4.3 Derivada de cada variable de estado

$$\dot{x}_1 = \Delta\dot{\theta} = x_2 = (0)\,x_1 + (1)\,x_2 + (0)\,u$$

$$\dot{x}_2 = \Delta\ddot{\theta} = -\left(\frac{m g d}{I}\cos\theta_0\right)x_1 - \left(\frac{b}{I}\right)x_2 + \left(\frac{1}{I}\right)u$$

$$y = x_1 = (1)\,x_1 + (0)\,x_2 + (0)\,u$$

### 4.4 Forma matricial ($\dot{x} = A x + B u,\; y = C x + D u$)

$$\begin{bmatrix} \dot{x}_1 \\ \dot{x}_2 \end{bmatrix} = \begin{bmatrix} 0 & 1 \\ -\dfrac{m g d}{I}\cos\theta_0 & -\dfrac{b}{I} \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \end{bmatrix} + \begin{bmatrix} 0 \\ \dfrac{1}{I} \end{bmatrix} u$$

#### Caso 1: Salida solo con encoder ($y = \Delta\theta$)

$$y = \begin{bmatrix} 1 & 0 \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \end{bmatrix} + \begin{bmatrix} 0 \end{bmatrix} u$$

$$A = \begin{bmatrix} 0 & 1 \\ -\dfrac{m g d}{I}\cos\theta_0 & -\dfrac{b}{I} \end{bmatrix}, \qquad B = \begin{bmatrix} 0 \\ \dfrac{1}{I} \end{bmatrix}, \qquad C = \begin{bmatrix} 1 & 0 \end{bmatrix}, \qquad D = \begin{bmatrix} 0 \end{bmatrix}$$

#### Caso 2: Salida con encoder + IMU/giroscopio ($y_1 = \Delta\theta,\; y_2 = \Delta\dot{\theta}$)

$$y = \begin{bmatrix} y_1 \\ y_2 \end{bmatrix} = \begin{bmatrix} \Delta\theta \\ \Delta\dot{\theta} \end{bmatrix} = \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \end{bmatrix} + \begin{bmatrix} 0 \\ 0 \end{bmatrix} u$$

$$C = \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix}, \qquad D = \begin{bmatrix} 0 \\ 0 \end{bmatrix}$$

*(Con entrada PWM $\Delta u$: $B = \begin{bmatrix} 0 \\ k(\theta_0) \end{bmatrix}$)*.

### 4.5 Ley de control LQR ($2\times 2$)

$$J = \int_{0}^{\infty} \left( x^T Q\, x + u^T R\, u \right) dt$$

$$u = -K x = -\begin{bmatrix} K_1 & K_2 \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \end{bmatrix} = -K_1\,\Delta\theta - K_2\,\Delta\dot{\theta}$$

$$\dot{x} = (A - B K)\,x$$
