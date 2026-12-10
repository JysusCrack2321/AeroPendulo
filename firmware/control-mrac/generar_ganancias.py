#!/usr/bin/env python3
"""Escribe src/ganancias_mrac.h desde control/mrac_ganancias.mat (salida de control/diseno_mrac.m)."""
from pathlib import Path

import numpy as np
import scipy.io

aqui = Path(__file__).resolve().parent
M = scipy.io.loadmat(aqui.parent.parent / "control" / "mrac_ganancias.mat")
th, Kth, Kw = (np.ravel(M[k]).astype(float) for k in ("th", "Kth", "Kw"))
Amd, PB = np.atleast_2d(M["Amd"]).astype(float), np.atleast_2d(M["PB"]).astype(float)
r_u0, u0 = np.ravel(M["r_u0"]).astype(float), np.ravel(M["u0"]).astype(float)
gamma, kmax = np.ravel(M["gamma"]).astype(float), np.ravel(M["kmax"]).astype(float)
zona, sigma = float(np.ravel(M["zona"])[0]), float(np.ravel(M["sigma"])[0])
assert np.allclose(np.diff(r_u0), 1.0) and r_u0[0] == 0, "u0 debe venir cada 1 grado desde 0"

fmt = lambda v: ", ".join(f"{x:.6e}f" for x in v)
texto = f"""// Generado por generar_ganancias.py desde control/mrac_ganancias.mat (control/diseno_mrac.m). No editar a mano.
// u = u0(r) - Kth(r) (theta - r) - Kw(r) omega - kh . [theta - r, omega, 1]
// modelo: [thm - r, wm][k+1] = Amd(r) [thm - r, wm][k];  adaptacion: kh += Ts gamma phi (eps . PB(r))
#pragma once

constexpr int N_K = {len(th)};
const float K_TH0[N_K] = {{{fmt(th)}}};
const float K_TH[N_K]  = {{{fmt(Kth)}}};
const float K_W[N_K]   = {{{fmt(Kw)}}};
const float AM11[N_K]  = {{{fmt(Amd[:, 0])}}};
const float AM12[N_K]  = {{{fmt(Amd[:, 1])}}};
const float AM21[N_K]  = {{{fmt(Amd[:, 2])}}};
const float AM22[N_K]  = {{{fmt(Amd[:, 3])}}};
const float PB1[N_K]   = {{{fmt(PB[:, 0])}}};
const float PB2[N_K]   = {{{fmt(PB[:, 1])}}};

constexpr float GAMMA[3] = {{{fmt(gamma)}}};
constexpr float K_MAX[3] = {{{fmt(kmax)}}};
constexpr float ZONA_MUERTA = {zona:.6e}f;
constexpr float SIGMA = {sigma:.6e}f;

constexpr int N_U0 = {len(u0)};
const float U0[N_U0] = {{{fmt(u0)}}};
"""
(aqui / "src" / "ganancias_mrac.h").write_text(texto)
print(f"src/ganancias_mrac.h: {len(th)} puntos ({th[0]:.0f}-{th[-1]:.0f} grados), gamma={gamma}, kmax={kmax}")
