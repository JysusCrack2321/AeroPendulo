#!/usr/bin/env python3
"""Escribe src/ganancias_hinf.h desde control/hinf_ganancias.mat (salida de control/diseno_hinf.m)."""
from pathlib import Path

import numpy as np
import scipy.io

aqui = Path(__file__).resolve().parent
H = scipy.io.loadmat(aqui.parent.parent / "control" / "hinf_ganancias.mat")
th, Ki, Kth, Kw = (np.ravel(H[k]).astype(float) for k in ("th", "Ki", "Kth", "Kw"))
r_u0, u0 = np.ravel(H["r_u0"]).astype(float), np.ravel(H["u0"]).astype(float)
assert np.allclose(np.diff(r_u0), 1.0) and r_u0[0] == 0, "u0 debe venir cada 1 grado desde 0"

fmt = lambda v: ", ".join(f"{x:.5f}f" for x in v)
texto = f"""// Generado por generar_ganancias.py desde control/hinf_ganancias.mat (control/diseno_hinf.m). No editar a mano.
// u = u0(r) - Ki(r) xi - Kth(r) (theta - r) - Kw(r) omega,  xi = integral de (theta - r)   (H-infinito por estado)
// unidades: duty/(grado s), duty/grado, duty/(grado/s); u0 en duty cada 1 grado desde 0
#pragma once

constexpr int N_K = {len(th)};
const float K_TH0[N_K] = {{{fmt(th)}}};
const float K_I[N_K]   = {{{fmt(Ki)}}};
const float K_TH[N_K]  = {{{fmt(Kth)}}};
const float K_W[N_K]   = {{{fmt(Kw)}}};

constexpr int N_U0 = {len(u0)};
const float U0[N_U0] = {{{fmt(u0)}}};
"""
(aqui / "src" / "ganancias_hinf.h").write_text(texto)
print(f"src/ganancias_hinf.h: {len(th)} puntos de K ({th[0]:.0f}-{th[-1]:.0f} grados), u0 de 0 a {r_u0[-1]:.0f} grados")
