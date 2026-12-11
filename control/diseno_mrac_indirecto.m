% MRAC indirecto del aeropendulo sobre el LQR: modelo de referencia = lazo cerrado LQR, estimador de parametros y
% ganancias recalculadas por equivalencia cierta (ctrl_mrac_ind.m). Controla posicion y velocidad (omega de la IMU).
% Simula el cambio de masa en marcha sobre la planta de validacion (retardo del empuje p.tau_m) y genera
% firmware/control-unificado/src/mrac_ind.h con la sintonia y los parametros nominales.
close all; clear;
aqui = fileparts(mfilename('fullpath'));
figs = fullfile(aqui, 'figuras'); if ~exist(figs, 'dir'), mkdir(figs); end
guardar = @(f, nombre) exportgraphics(f, fullfile(figs, nombre), 'Resolution', 150);
p = parametros();
M = mrac_ind_parametros();
fid = fopen(fullfile(aqui, 'resultados_mrac_indirecto.txt'), 'w');
out = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

nom = [p.R/p.I*180/pi; p.w2*180/pi; p.a];
out('MRAC indirecto: w'' = th1 F(u) - th2 sin(theta) - th3 w + th4\n');
out('  nominales: th1 = %.4g grados/s^2/N, th2 = %.4g grados/s^2, th3 = %.3g 1/s, th4 = 0\n', nom);
out('  modelo de referencia: Am(r) = A(r) - B(r) K_lqr(r) (lqr_ganancias.mat); con rho = rho0 las ganancias son las del LQR\n');
out('  estimador: lambda = %g 1/s, Gamma = %s, zona muerta = %g grados/s\n', M.lam, mat2str(M.Gamma), M.zona);
out('  planta de validacion: retardo del empuje tau = %.2f s, ruido del encoder %.2f grados, giroscopio %.1f grados/s\n', ...
    p.tau_m, p.sig_enc, p.sig_giro);

%% 1) Cambio de masa en marcha: +3 g a 65 mm a los 25 s, referencia 90 -> 120 -> 90
m_add = 0.003; r_add = 0.065; t_m = 25;
rf = @(t) 90 + 30*(t >= 10 & t < 18) + 30*(t >= 40 & t < 48);
T = 60;
S = sim_aeropendulo(p, ctrl_mrac_ind(M), struct('tau_m', p.tau_m, 'm_add', m_add, 'r_add', r_add, 't_m', t_m), rf, T);
I2 = p.I + m_add*r_add^2; mgd2 = p.mgd + m_add*p.g*r_add;
rho_real = [p.I/I2, (mgd2/I2)/(p.mgd/p.I), p.I/I2, 0];
f = figure('Position', [80 80 1100 800]);
subplot(3,1,1);
plot(S.t, S.r, 'k--', S.t, S.extra(:,1), ':', S.t, S.y, 'LineWidth', 1.2); grid on; ylabel('\theta [grados]');
xline(t_m, 'r-', '+3 g'); legend('r', '\theta_m (modelo)', '\theta', 'Location', 'southeast');
title('MRAC indirecto sobre el LQR: seguimiento del modelo de referencia con cambio de masa en marcha');
subplot(3,1,2);
plot(S.t, S.u, 'LineWidth', 1); yline(p.u_max, 'r--', 'saturacion'); grid on; ylabel('u [duty]'); xline(t_m, 'r-');
subplot(3,1,3);
plot(S.t, S.extra(:, 2:5), 'LineWidth', 1.2); hold on;
plot([t_m T], [rho_real(1:3); rho_real(1:3)], 'k:', 'LineWidth', 1);
grid on; ylabel('\rho estimado'); xlabel('t [s]'); xline(t_m, 'r-');
legend('\rho_1 (empuje/I)', '\rho_2 (mgd/I)', '\rho_3 (b/I)', '\rho_4 (sesgo)', 'valor real tras la masa', 'Location', 'west');
guardar(f, 'mraci_d01_cambio_masa.png');
fin = S.t > 32 & S.t < 40;
out('\nCambio de masa (+%.0f g a %.0f mm en t = %.0f s):\n', m_add*1e3, r_add*1e3, t_m);
out('  rho real despues:   %s\n', mat2str(rho_real(1:3), 3));
out('  rho estimado (t=40): %s\n', mat2str(S.extra(find(S.t >= 40, 1), 2:5), 3));
out('  |theta - r| medio entre 32 y 40 s: %.2f grados\n', mean(abs(S.e(fin))));
out('  Con Gamma 5 veces mayor el lazo se vuelve inestable con el retardo de la helice (ver resultados_comparacion)\n');

%% 2) Con y sin modificacion sigma: 90 s con ruido, escalones y la masa agregada a los 25 s
Mp = M; Mp.sigma = 0; Mp.zona = 0; Mp.rho_min = [0.05 0.05 0.01 -3]; Mp.rho_max = [20 20 50 3];
rf2 = @(t) 90 + 30*(mod(t, 20) >= 10);
c2 = struct('tau_m', p.tau_m, 'm_add', m_add, 'r_add', r_add, 't_m', t_m);
Ss = sim_aeropendulo(p, ctrl_mrac_ind(M), c2, rf2, 90);
Sp = sim_aeropendulo(p, ctrl_mrac_ind(Mp), c2, rf2, 90);
f = figure('Position', [80 80 1100 800]);
subplot(3,1,1);
plot(Sp.t, Sp.y, Ss.t, Ss.y, Ss.t, Ss.r, 'k--', 'LineWidth', 1.1); grid on; ylabel('\theta [grados]'); xline(t_m, 'r-', '+3 g');
legend('sin \sigma ni zona muerta', 'con \sigma = 0.05 y zona muerta', 'r', 'Location', 'southeast'); ylim([40 180]);
title('MRAC indirecto: efecto de la modificacion \sigma');
subplot(3,1,2);
plot(Sp.t, Sp.extra(:, 2:4), '--', 'LineWidth', 1); hold on; set(gca, 'ColorOrderIndex', 1);
plot(Ss.t, Ss.extra(:, 2:4), 'LineWidth', 1.3); plot([t_m 90], [rho_real(1:3); rho_real(1:3)], 'k:');
grid on; ylabel('\rho_1, \rho_2, \rho_3'); xline(t_m, 'r-'); legend('\rho_1', '\rho_2', '\rho_3', 'Location', 'northwest');
subplot(3,1,3);
plot(Sp.t, Sp.e, Ss.t, Ss.e, 'LineWidth', 1); grid on; ylabel('e [grados]'); xlabel('t [s]'); ylim([-15 15]); xline(t_m, 'r-');
guardar(f, 'mraci_d02_sigma.png');
ult = Ss.t > 80; ulp = Sp.t > 80;
out('\nModificacion sigma (90 s, masa a los %g s):\n', t_m);
out('  sin sigma: rho final %s, error de parametros %s, |e| medio (80-90 s) %.2f grados, max|e| tras 40 s %.1f\n', ...
    mat2str(Sp.extra(end, 2:4), 3), mat2str(Sp.extra(end, 2:4) - rho_real(1:3), 2), mean(abs(Sp.e(ulp))), max(abs(Sp.e(Sp.t > 40))));
out('  con sigma: rho final %s, error de parametros %s, |e| medio (80-90 s) %.2f grados, max|e| tras 40 s %.1f\n', ...
    mat2str(Ss.extra(end, 2:4), 3), mat2str(Ss.extra(end, 2:4) - rho_real(1:3), 2), mean(abs(Ss.e(ult))), max(abs(Ss.e(Ss.t > 40))));

%% 3) Encabezado para el firmware unificado
h = fullfile(aqui, '..', 'firmware', 'control-unificado', 'src', 'mrac_ind.h');
if ~exist(fileparts(h), 'dir'), mkdir(fileparts(h)); end
fh = fopen(h, 'w');
fprintf(fh, '// Generado por control/diseno_mrac_indirecto.m (mrac_ind_parametros.m). No editar a mano.\n#pragma once\n\n');
fprintf(fh, 'constexpr float MI_TH1 = %s;   // R/I [grados/s^2/N]\n', lit(nom(1)));
fprintf(fh, 'constexpr float MI_TH2 = %s;   // mgd/I [grados/s^2]\n', lit(nom(2)));
fprintf(fh, 'constexpr float MI_TH3 = %s;   // b/I [1/s]\n', lit(nom(3)));
fprintf(fh, 'constexpr float MI_W2 = %s, MI_A = %s, MI_LAM = %s;   // mgd/I [1/s^2], b/I [1/s], estimador [1/s]\n', lit(p.w2), lit(p.a), lit(M.lam));
fprintf(fh, 'constexpr float MI_GAMMA[4] = {%s};\n', lits(M.Gamma));
fprintf(fh, 'constexpr float MI_ZONA = %s, MI_SIGMA = %s;\n', lit(M.zona), lit(M.sigma));
fprintf(fh, 'constexpr float MI_RHO_MIN[4] = {%s};\n', lits(M.rho_min));
fprintf(fh, 'constexpr float MI_RHO_MAX[4] = {%s};\n', lits(M.rho_max));
fprintf(fh, 'constexpr float F_CUAD[3] = {%s};   // F(u) = a u^2 + b u + c [N]\n', lits(p.Fcuad));
fclose(fh);
out('  -> %s\n', 'firmware/control-unificado/src/mrac_ind.h');
fclose(fid);

function s = lit(x)
    s = sprintf('%.7g', x);
    if ~any(s == '.' | s == 'e'), s = [s '.0']; end
    s = [s 'f'];
end

function s = lits(v)
    s = strjoin(arrayfun(@lit, v, 'UniformOutput', false), ', ');
end
