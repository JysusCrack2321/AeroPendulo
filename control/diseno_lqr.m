% Diseno del LQR del aeropendulo, sobre el mismo modelo del PID.
%   I th'' = F(u) R - m g d sin(th) - b th'      th en grados desde colgado
% Linealizado en th0, con estado x = [th - r, w] (grados, grados/s):
%   A(th0) = [0 1; -w2 cos(th0)  -a],   B(th0) = [0; k(th0)],   k(th0) = F'(u0) R / I
% Ley: u = u0(r) - K(r) x, con u0(r) el duty de equilibrio (prealimentacion) y K(r) programada por angulo.
% Sin integrador: el error estacionario depende de que u0(r) sea exacto (seccion 7).
close all; clear;
aqui = fileparts(mfilename('fullpath'));
figs = fullfile(aqui, 'figuras'); if ~exist(figs, 'dir'), mkdir(figs); end
guardar = @(f, nombre) exportgraphics(f, fullfile(figs, nombre), 'Resolution', 150);
p = parametros();
Ts = p.Ts;
fid = fopen(fullfile(aqui, 'resultados_lqr.txt'), 'w');
out = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

%% 1) Punto de operacion y modelo en espacio de estados
ths = 0:1:180;
u0 = zeros(size(ths)); kinc = u0;
for k = 1:numel(ths)
    c = p.Fcuad; c(3) = c(3) - p.mgd * sind(ths(k)) / p.R;
    rr = roots(c); rr = rr(imag(rr) == 0 & rr >= 0 & rr <= p.u_max);
    u0(k) = min(rr);
    kinc(k) = (2*p.Fcuad(1)*u0(k) + p.Fcuad(2)) * p.R / p.I * 180/pi;   % [grados/s^2 por duty]
end
du0 = gradient(u0, ths);                                                % du0/dr [duty/grado]

out('Planta: mgd/I = %.1f 1/s^2, b/I = %.2f 1/s, Ts = %.0f ms\n', p.w2, p.a, 1e3*Ts);
out('  th0   u0[duty]  k(th0)[°/s^2/duty]  polos de A          rango de ctrb(A, B)\n');
for th = [30 45 90 120 135 150]
    [Aa, Ba, A, B] = planta_discreta(th, interp1(ths, kinc, th), p);
    out('  %3d   %6.1f    %6.1f              %-20s %d de 2\n', th, interp1(ths, u0, th), interp1(ths, kinc, th), ...
        mat2str(round(eig(A).', 2)), rank(ctrb(Aa, Ba)));
end

%% 2) Pesos de Bryson y eleccion de R
% Q = diag(1/th_max^2, 1/w_max^2), R = 1/u_max^2. Se barre u_max: mas u_max = mas ancho de banda.
pesos = struct('th_max', 10, 'w_max', 90, 'u_max', 10);   % grados, grados/s, duty
bryson = @(ps) deal(diag([1/ps.th_max^2, 1/ps.w_max^2]), 1/ps.u_max^2);
umaxs = [3 5 10 20 40 80];
wc = zeros(numel(umaxs), 2); MF = wc; ruido_u = wc;
angs = [90 150];
for i = 1:numel(umaxs)
    ps = pesos; ps.u_max = umaxs(i);
    [Q, R] = bryson(ps);
    for j = 1:2
        [Aa, Ba] = planta_discreta(angs(j), interp1(ths, kinc, angs(j)), p);
        K = dlqr(Aa, Ba, Q, R);
        [~, pm, ~, wcp] = margin(ss(Aa, Ba, K, 0, Ts));
        wc(i, j) = wcp; MF(i, j) = pm;
        ruido_u(i, j) = sqrt((K(1)*p.sigma_theta)^2 + (K(2)*3.0)^2);    % std de u por ruido de encoder y giroscopio
    end
end
f = figure('Position', [100 100 1000 420]);
subplot(1,3,1); semilogx(umaxs, wc, 'o-', 'LineWidth', 1.2); hold on; yregion(17, 22, 'FaceColor', [0.6 0.6 0.6]);
xline(pesos.u_max, 'k--'); grid on; xlabel('u_{max} de Bryson [duty]'); ylabel('\omega_c [rad/s]');
legend('90°', '150°', 'cruce del PID', 'Location', 'northwest'); title('Cruce de ganancia');
subplot(1,3,2); semilogx(umaxs, MF, 'o-', 'LineWidth', 1.2); xline(pesos.u_max, 'k--'); grid on;
xlabel('u_{max} [duty]'); ylabel('MF [grados]'); title('Margen de fase');
subplot(1,3,3); semilogx(umaxs, ruido_u, 'o-', 'LineWidth', 1.2); hold on; yline(4, ':', 'PID (sim.)');
xline(pesos.u_max, 'k--'); grid on; xlabel('u_{max} [duty]'); ylabel('\sigma_u [duty]'); title('Ruido de sensores en u');
sgtitle('Eleccion del peso de la entrada (\theta_{max} = 10°, \omega_{max} = 90 °/s)');
guardar(f, 'lqr_d01_eleccion_pesos.png');
out('\nPesos de Bryson: th_max = %g°, w_max = %g°/s, u_max = %g duty\n', pesos.th_max, pesos.w_max, pesos.u_max);
out('  u_max:      %s\n  wc 90°:     %s rad/s\n  wc 150°:    %s rad/s\n', mat2str(umaxs), ...
    mat2str(round(wc(:,1).', 1)), mat2str(round(wc(:,2).', 1)));
out('  (u_max = %g deja el cruce cerca del PID, 17-22 rad/s; mas alto mete ruido y se acerca al motor sin modelar)\n', pesos.u_max);

%% 3) Ganancias programadas por angulo
[Q, R] = bryson(pesos);
th_dis = [30 45 60 75 90 105 120 135 150 160];
Kp_tab = zeros(numel(th_dis), 2);
out('\nGanancias del LQR (duty/°, duty/(°/s)) y lazo cerrado:\n');
out('  th0    Kth     Kw     polos de lazo cerrado [1/s]               MF[°]  wc[rad/s]  MG inf[dB]\n');
polos_lc = cell(numel(th_dis), 1);
for i = 1:numel(th_dis)
    [Aa, Ba] = planta_discreta(th_dis(i), interp1(ths, kinc, th_dis(i)), p);
    K = dlqr(Aa, Ba, Q, R);
    Kp_tab(i, :) = K;
    pz = eig(Aa - Ba*K); polos_lc{i} = pz;
    ps_ = log(pz) / Ts;
    [gm, pm, ~, wcp] = margin(ss(Aa, Ba, K, 0, Ts));
    sm = allmargin(ss(Aa, Ba, K, 0, Ts));
    gmin = min([sm.GainMargin(sm.GainMargin < 1), inf]);
    out('  %3d  %6.3f  %6.3f   %-30s %5.1f  %5.1f      %6.1f\n', th_dis(i), K, ...
        strjoin(arrayfun(@(z) sprintf('%.1f%+.1fi', real(z), imag(z)), ps_.', 'UniformOutput', false), ' '), ...
        pm, wcp, 20*log10(gmin));
end
L.th = th_dis(:); L.Kth = Kp_tab(:,1); L.Kw = Kp_tab(:,2);
L.r_u0 = ths(:); L.u0 = u0(:); L.pesos = pesos; L.Ts = Ts;
save(fullfile(aqui, 'lqr_ganancias.mat'), '-struct', 'L');
out('  -> lqr_ganancias.mat (lo carga parametros_lqr.m para aeropendulo_lqr.slx y para el firmware)\n');

f = figure('Position', [100 100 1000 420]);
subplot(1,2,1); plot(th_dis, Kp_tab, 'o-', 'LineWidth', 1.3); grid on;
xlabel('\theta_0 [grados]'); legend('K_\theta [duty/°]', 'K_\omega [duty/(°/s)]', 'Location', 'northwest');
title('Ganancias programadas K(\theta_0)');
subplot(1,2,2); plot(ths, u0, 'LineWidth', 1.3); grid on; xlabel('r [grados]'); ylabel('u_0(r) [duty]');
title('Prealimentacion: duty de equilibrio u_0(r)');
guardar(f, 'lqr_d02_ganancias.png');

%% 4) Polos de lazo cerrado
f = figure('Position', [100 100 1000 450]);
colores = parula(numel(th_dis) + 2);
subplot(1,2,1); hold on;
for i = 1:numel(th_dis)
    ps_ = log(polos_lc{i}) / Ts;
    plot(real(ps_), imag(ps_), 'o', 'Color', colores(i,:), 'MarkerFaceColor', colores(i,:), 'DisplayName', sprintf('%d°', th_dis(i)));
    pa = roots([1 p.a p.w2*cosd(th_dis(i))]);
    plot(real(pa), imag(pa), 'x', 'Color', colores(i,:), 'HandleVisibility', 'off');
end
xline(0, 'k'); grid on; xlabel('Re [1/s]'); ylabel('Im [rad/s]'); legend('Location', 'eastoutside');
title('Plano s: x planta en lazo abierto, o lazo cerrado');
subplot(1,2,2); hold on;
plot(cos(linspace(0, 2*pi, 200)), sin(linspace(0, 2*pi, 200)), 'k');
for i = 1:numel(th_dis)
    plot(real(polos_lc{i}), imag(polos_lc{i}), 'o', 'Color', colores(i,:), 'MarkerFaceColor', colores(i,:));
end
axis equal; grid on; xlim([0.7 1.05]); ylim([-0.15 0.15]); xlabel('Re z'); ylabel('Im z');
title('Plano z (Ts = 10 ms)');
guardar(f, 'lqr_d03_polos.png');

%% 5) Lazo abierto cortado en la entrada de la planta: Bode y Nyquist
f = figure('Position', [100 100 1100 450]);
subplot(1,2,1);
for th = [45 90 120 150]
    [Aa, Ba] = planta_discreta(th, interp1(ths, kinc, th), p);
    bode(ss(Aa, Ba, interp1(th_dis, Kp_tab, th), 0, Ts), {0.1, pi/Ts}); hold on;
end
grid on; legend('45°', '90°', '120°', '150°', 'Location', 'southwest'); title('L(z) = K (zI - A)^{-1} B');
subplot(1,2,2); hold on;
for th = [45 90 120 150]
    [Aa, Ba] = planta_discreta(th, interp1(ths, kinc, th), p);
    [re, im] = nyquist(ss(Aa, Ba, interp1(th_dis, Kp_tab, th), 0, Ts), logspace(-2, log10(pi/Ts), 3000));
    plot(squeeze(re), squeeze(im), 'LineWidth', 1.1);
end
plot(-1, 0, 'r+', 'MarkerSize', 12, 'LineWidth', 2);
plot(-1 + cos(linspace(0, 2*pi, 200)), sin(linspace(0, 2*pi, 200)), 'r:');
axis equal; grid on; xlim([-3 1]); ylim([-2.5 1]); xlabel('Re'); ylabel('Im');
legend('45°', '90°', '120°', '150°', '-1', 'circulo unitario en -1', 'Location', 'southwest');
title('Nyquist del lazo abierto en la entrada');
guardar(f, 'lqr_d04_lazo_abierto.png');

%% 6) Robustez: radio espectral con la planta perturbada (K programada frente a K fija de 90°)
esq = struct('I', [0.86 1.16], 'b', [0.5 2], 'Ka', [0.8 1.2], 'mgd', [0.9 1.3]);
[gI, gb, gK, gm_] = ndgrid(esq.I, esq.b, esq.Ka, esq.mgd);
th_rob = 30:5:160;
peor = zeros(numel(th_rob), 2);
K90 = Kp_tab(th_dis == 90, :);
for i = 1:numel(th_rob)
    Kprog = interp1(th_dis, Kp_tab, th_rob(i));
    for n = 1:numel(gI)
        fpl = struct('I', gI(n), 'b', gb(n), 'Ka', gK(n), 'mgd', gm_(n));
        [Aa, Ba] = planta_discreta(th_rob(i), interp1(ths, kinc, th_rob(i)), p, fpl);
        peor(i, 1) = max(peor(i, 1), max(abs(eig(Aa - Ba*Kprog))));
        peor(i, 2) = max(peor(i, 2), max(abs(eig(Aa - Ba*K90))));
    end
end
f = figure('Position', [100 100 800 420]);
plot(th_rob, peor, 'o-', 'LineWidth', 1.3); hold on; yline(1, 'r--', 'limite de estabilidad');
grid on; xlabel('\theta_0 [grados]'); ylabel('max |polo| en el peor caso');
legend('K programada', 'K fija de 90°', 'Location', 'northwest');
title('Robustez: I \pm15 %, b x0.5-2, K_a \pm20 %, mgd -10/+30 % (16 combinaciones)');
guardar(f, 'lqr_d05_robustez.png');
out('\nRobustez (peor radio espectral, 16 esquinas): K programada %.4f, K fija de 90° %.4f (inestable desde %d°)\n', ...
    max(peor(:,1)), max(peor(:,2)), th_rob(find(peor(:,2) >= 1, 1)));

%% 7) Escalon lineal de 15° en varios puntos de operacion, con prealimentacion u0(r)
% u = u0(r) - Kth (th - r) - Kw w  ->  du = (du0/dr + Kth) dr - Kth dth - Kw w
f = figure('Position', [100 100 1000 650]);
out('\nEscalon lineal de 15° (discreto, con prealimentacion, modelo exacto):\n');
for th = [45 90 120 150]
    [Aa, Ba] = planta_discreta(th, interp1(ths, kinc, th), p);
    K = interp1(th_dis, Kp_tab, th);
    g = interp1(ths, du0, th) + K(1);
    sys = ss(Aa - Ba*K, Ba*g, [1 0; -K], [0; g], Ts);
    [y, t] = step(15*sys, 3);
    info = stepinfo(y(:,1), t, 15, 'SettlingTimeThreshold', 0.02);
    out('  th0 = %3d: Mp = %5.1f %%, ts = %.2f s, du pico = %5.1f duty, final = %.2f°\n', th, info.Overshoot, ...
        info.SettlingTime, max(abs(y(:,2))), y(end,1));
    subplot(2,1,1); plot(t, y(:,1), 'LineWidth', 1.2, 'DisplayName', sprintf('%d°', th)); hold on;
    subplot(2,1,2); stairs(t, y(:,2), 'LineWidth', 1.1, 'DisplayName', sprintf('%d°', th)); hold on;
end
subplot(2,1,1); yline(15, 'k--', 'HandleVisibility', 'off'); grid on; ylabel('\delta\theta [grados]');
legend('Location', 'southeast'); title('Escalon lineal de 15° con el LQR en cada punto de operacion');
subplot(2,1,2); grid on; ylabel('\delta u [duty]'); xlabel('t [s]');
guardar(f, 'lqr_d06_escalon_lineal.png');

%% 8) Error estacionario sin integrador (planta no lineal en equilibrio)
% quieto: fKa F(u) R = mgd' sin(th),  u = u0(r) - Kth(r) (th - r)
casos = {1.0, 0, 'modelo exacto'; 0.9, 0, 'empuje -10 %'; 1.1, 0, 'empuje +10 %'; 1.0, 3.34e-3*p.g*0.065, 'moneda 3.34 g a 65 mm'};
rs = 30:5:160;
ess = zeros(numel(rs), size(casos, 1));
for j = 1:size(casos, 1)
    for i = 1:numel(rs)
        r = rs(i); Kth = interp1(th_dis, Kp_tab(:,1), r);
        uq = @(th) min(max(interp1(ths, u0, r) - Kth*(th - r), 0), p.u_max);
        bal = @(th) casos{j,1} * max(polyval(p.Fcuad, uq(th)), 0) * p.R - (p.mgd + casos{j,2}) * sind(th);
        thg = r + (-60:0.01:60);                     % raiz de equilibrio mas cercana a r
        v = arrayfun(bal, thg);
        ic = find(sign(v(1:end-1)) ~= sign(v(2:end)));
        [~, m] = min(abs(thg(ic) - r));
        ess(i, j) = r - thg(ic(m));
    end
end
f = figure('Position', [100 100 800 420]);
plot(rs, ess, 'o-', 'LineWidth', 1.2); grid on; yline(0, 'k');
xlabel('referencia r [grados]'); ylabel('e_{ss} = r - \theta [grados]');
legend(casos(:,3), 'Location', 'best'); title('Error estacionario del LQR sin integrador');
guardar(f, 'lqr_d07_error_estacionario.png');
out('\nError estacionario r - theta [grados] sin integrador:\n  r:%s\n', sprintf('%7d', rs(1:5:end)));
for j = 1:size(casos, 1)
    out('  %-22s%s\n', casos{j,3}, sprintf('%7.2f', ess(1:5:end, j)));
end
fclose(fid);

%% funciones locales
function [Ad, Bd, A, B] = planta_discreta(th0, kinc_th0, p, f)
    % f: factores sobre I, b, Ka, mgd de la planta real (robustez)
    if nargin < 4, f = struct('I', 1, 'b', 1, 'Ka', 1, 'mgd', 1); end
    A = [0 1; -p.w2*f.mgd/f.I*cosd(th0)  -p.a*f.b/f.I];
    B = [0; kinc_th0*f.Ka/f.I];
    sd = c2d(ss(A, B, eye(2), 0), p.Ts, 'zoh');
    Ad = sd.A;
    Bd = sd.B;
end
