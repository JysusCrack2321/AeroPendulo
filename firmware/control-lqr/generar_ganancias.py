#!/usr/bin/env python3
"""Escribe src/ganancias_lqr.h desde control/lqr_ganancias.mat (salida de control/diseno_lqr.m)."""
from pathlib import Path

import numpy as np
import scipy.io

aqui = Path(__file__).resolve().parent
L = scipy.io.loadmat(aqui.parent.parent / "control" / "lqr_ganancias.mat")
th, Kth, Kw = (np.ravel(L[k]).astype(float) for k in ("th", "Kth", "Kw"))
r_u0, u0 = np.ravel(L["r_u0"]).astype(float), np.ravel(L["u0"]).astype(float)
assert np.allclose(np.diff(r_u0), 1.0) and r_u0[0] == 0, "u0 debe venir cada 1 grado desde 0"

fmt = lambda v: ", ".join(f"{x:.5f}f" for x in v)
texto = f"""// Generado por generar_ganancias.py desde control/lqr_ganancias.mat (control/diseno_lqr.m). No editar a mano.
// u = u0(r) - Kth(r) (theta - r) - Kw(r) omega   (LQR sin integrador)
// unidades: duty/grado, duty/(grado/s); u0 en duty cada 1 grado desde 0
#pragma once

constexpr int N_K = {len(th)};
const float K_TH0[N_K] = {{{fmt(th)}}};
const float K_TH[N_K]  = {{{fmt(Kth)}}};
const float K_W[N_K]   = {{{fmt(Kw)}}};

constexpr int N_U0 = {len(u0)};
const float U0[N_U0] = {{{fmt(u0)}}};
"""
(aqui / "src" / "ganancias_lqr.h").write_text(texto)
print(f"src/ganancias_lqr.h: {len(th)} puntos de K ({th[0]:.0f}-{th[-1]:.0f} grados), u0 de 0 a {r_u0[-1]:.0f} grados")
