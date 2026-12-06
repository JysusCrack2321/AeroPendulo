# LQR del aeropéndulo (Python)

Misma planta que el PID: lee `control/parametros.m` (mgd/I, b/I, I, F(u) cuadrática, Ts = 10 ms).

Estado x = [θ − r, ω], sin integrador. Ley: u = u₀(r) − K(r)·x, saturada 0–255.
u₀(r) es el duty de equilibrio (prealimentación) y K(r) se interpola entre los diseños de 30° a 160°.
θ sale del AS5600 y ω del giroscopio del MPU6050 (ya calibrado en `firmware/control-pid`).

A(θ₀) = [0 1; −(mgd/I)·cos θ₀  −b/I],  B(θ₀) = [0; R·F′(u₀)/I], discretizadas con ZOH.

Pesos de Bryson: θ 10°, ω 90 °/s, u 10 duty. Sin integrador queda error estacionario si u₀(r) no es exacto.

| archivo | qué hace |
|---|---|
| `planta.py` | lee `parametros.m`, F(u), u₀(θ₀) y la linealización |
| `diseno_lqr.py` | `dlqr` por ángulo, polos, márgenes y robustez (I, b, Ka, mgd) → `diseno_lqr.json` |
| `simular_no_lineal.py` | LQR frente al PID en la secuencia del firmware, perturbación y robustez → `figuras/lqr_*.png` |

    python diseno_lqr.py && python simular_no_lineal.py    # unos 2 min
