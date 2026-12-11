function M = mrac_ind_parametros()
% Sintonia del MRAC indirecto sobre el LQR (la usan ctrl_mrac_ind.m, diseno_mrac_indirecto.m y el firmware unificado)
M.lam = 20;                       % polo del estimador serie-paralelo [1/s]
M.Gamma = [2e-6, 2e-6, 5e-5, 2e-6];
M.sigma = 0.05;                   % modificacion sigma: fuga hacia rho0 [1/s]
M.zona = 3.0;                     % zona muerta del error de estimacion [grados/s] (~2 sigma del giroscopio)
M.rho0 = [1, 1, 1, 0];
M.rho_min = [0.4, 0.4, 0.2, -0.3];
M.rho_max = [2.5, 5.0, 5.0, 0.3];
end
