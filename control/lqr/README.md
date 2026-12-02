# LQI del aeropéndulo (Python)

Misma planta que el PID: lee `control/parametros.m` (mgd/I, b/I, I, F(u) cuadrática, Ts = 10 ms).

Estado x = [θ − r, ω, z], con z_{k+1} = z_k + Ts·(θ − r). Ley: u = u₀(r) − K(r)·x, saturada 0–255 y con antiwindup.
u₀(r) es el duty de equilibrio (prealimentación) y K(r) se interpola entre los diseños de 30° a 160°.
θ sale del AS5600 y ω del giroscopio del MPU6050 (ya calibrado en `firmware/control-pid`).

A(θ₀) = [0 1; −(mgd/I)·cos θ₀  −b/I],  B(θ₀) = [0; R·F′(u₀)/I], discretizadas con ZOH y aumentadas con z.

Pesos de Bryson: θ 10°, ω 90 °/s, z 5 °·s, u 10 duty. Cruce en 16–19 rad/s, como el PID.

| archivo | qué hace |
|---|---|
| `planta.py` | lee `parametros.m`, F(u), u₀(θ₀) y la linealización |
| `diseno_lqr.py` | `dlqr` por ángulo, polos, márgenes y robustez (I, b, Ka, mgd) → `diseno_lqr.json` |
| `simular_no_lineal.py` | LQI frente al PID en la secuencia del firmware, perturbación y robustez → `figuras/lqr_*.png` |

    python diseno_lqr.py && python simular_no_lineal.py    # unos 2 min
