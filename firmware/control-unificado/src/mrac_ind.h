// Generado por control/diseno_mrac_indirecto.m (mrac_ind_parametros.m). No editar a mano.
#pragma once

constexpr float MI_TH1 = 92136.73f;   // R/I [grados/s^2/N]
constexpr float MI_TH2 = 5374.344f;   // mgd/I [grados/s^2]
constexpr float MI_TH3 = 0.9f;   // b/I [1/s]
constexpr float MI_W2 = 93.8f, MI_A = 0.9f, MI_LAM = 20.0f;   // mgd/I [1/s^2], b/I [1/s], estimador [1/s]
constexpr float MI_GAMMA[4] = {2e-06f, 2e-06f, 5e-05f, 2e-06f};
constexpr float MI_ZONA = 3.0f, MI_SIGMA = 0.05f;
constexpr float MI_RHO_MIN[4] = {0.4f, 0.4f, 0.2f, -0.3f};
constexpr float MI_RHO_MAX[4] = {2.5f, 5.0f, 5.0f, 0.3f};
constexpr float F_CUAD[3] = {-6.268e-07f, 0.0009799f, -0.01451f};   // F(u) = a u^2 + b u + c [N]
