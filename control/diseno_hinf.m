% Diseno H-infinito por realimentacion de estado del aeropendulo, sobre el mismo modelo del LQR.
%   I th'' = F(u) R - m g d sin(th) - b th' + tau_d      th en grados desde colgado
% Linealizado en th0 y discretizado (ZOH, Ts), con estado aumentado por la integral del error:
%   x = [xi, th - r, w],   xi[k+1] = xi[k] + Ts (th[k] - r)
% Ley: u = u0(r) - Ki xi - Kth (th - r) - Kw w, con K(r) programada por angulo (igual que el LQR).
%
% Planta generalizada (todo en unidades normalizadas, al estilo de Bryson):
%   w = perturbacion de entrada (duty equivalente), escalada por d_max
%   z = [xi/xi_max; e/th_max; w/w_max; u/u_max]
% Se resuelve el juego de suma cero en discreto (Riccati con R indefinida, idare) y se busca el
% gamma minimo por biseccion; el diseno usa gamma = FACTOR_GAMMA * gamma_min (margen frente al optimo).
close all; clear;
aqui = fileparts(mfilename('fullpath'));
figs = fullfile(aqui, 'figuras'); if ~exist(figs, 'dir'), mkdir(figs); end
guardar = @(f, nombre) exportgraphics(f, fullfile(figs, nombre), 'Resolution', 150);
p = parametros();
Ts = p.Ts;
fid = fopen(fullfile(aqui, 'resultados_hinf.txt'), 'w');
out = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

pesos = struct('xi_max', 10, 'th_max', 10, 'w_max', 90, 'u_max', 10, 'd_max', 10);  % °*s, °, °/s, duty, duty
FACTOR_GAMMA = 1.2;

%% 1) Punto de operacion (mismo calculo que diseno_lqr.m)
ths = 0:1:180;
u0 = zeros(size(ths)); kinc = u0;
for k = 1:numel(ths)
    c = p.Fcuad; c(3) = c(3) - p.mgd * sind(ths(k)) / p.R;
    rr = roots(c); rr = rr(imag(rr) == 0 & rr >= 0 & rr <= p.u_max);
    u0(k) = min(rr);
    kinc(k) = (2*p.Fcuad(1)*u0(k) + p.Fcuad(2)) * p.R / p.I * 180/pi;
end
du0 = gradient(u0, ths);
L = load(fullfile(aqui, 'lqr_ganancias.mat'));      % para comparar

out('H-infinito por realimentacion de estado con integrador\n');
out('Pesos: xi_max = %g °s, th_max = %g °, w_max = %g °/s, u_max = %g duty, d_max = %g duty; gamma = %.2f gamma_min\n', ...
    pesos.xi_max, pesos.th_max, pesos.w_max, pesos.u_max, pesos.d_max, FACTOR_GAMMA);

%% 2) Ganancias programadas por angulo
th_dis = [30 45 60 75 90 105 120 135 150 160];
Ktab = zeros(numel(th_dis), 3);
gmin = zeros(numel(th_dis), 1); gdis = gmin; nlqr = gmin; nhinf = gmin;
out('\n  th0     Ki       Kth      Kw     gamma_min  gamma   ||Tzw|| H-inf  ||Tzw|| LQR   max|polo|\n');
for i = 1:numel(th_dis)
    th = th_dis(i);
    [A, B, Bw, C, D] = generalizada(th, interp1(ths, kinc, th), p, pesos);
    gmin(i) = gamma_minimo(A, B, Bw, C, D);
    gdis(i) = FACTOR_GAMMA * gmin(i);
    K = hinf_estado(A, B, Bw, C, D, gdis(i));
    Ktab(i, :) = K;
    nhinf(i) = norma_lc(A, B, Bw, C, D, K, Ts);
    Klqr = [0 interp1(L.th, [L.Kth L.Kw], th)];      % el LQR no tiene integrador
    nlqr(i) = norma_lc(A, B, Bw, C, D, Klqr, Ts);
    out('  %3d  %7.4f  %7.4f  %7.4f   %7.3f   %7.3f   %9.3f   %11.3f      %.4f\n', th, K, gmin(i), gdis(i), ...
        nhinf(i), nlqr(i), max(abs(eig(A - B*K))));
end
H.th = th_dis(:); H.Ki = Ktab(:,1); H.Kth = Ktab(:,2); H.Kw = Ktab(:,3);
H.r_u0 = ths(:); H.u0 = u0(:); H.pesos = pesos; H.Ts = Ts; H.gamma = gdis; H.gamma_min = gmin;
save(fullfile(aqui, 'hinf_ganancias.mat'), '-struct', 'H');
out('  -> hinf_ganancias.mat (lo lee firmware/control-hinf/generar_ganancias.py)\n');
out('  (||Tzw|| LQR > 1e3 = el lazo no rechaza una perturbacion constante: sin integrador xi crece sin cota)\n');

f = figure('Position', [100 100 1000 420]);
subplot(1,2,1); plot(th_dis, Ktab, 'o-', 'LineWidth', 1.3); grid on; xlabel('\theta_0 [grados]');
legend('K_i [duty/(°s)]', 'K_\theta [duty/°]', 'K_\omega [duty/(°/s)]', 'Location', 'northwest');
title('Ganancias H_\infty programadas K(\theta_0)');
subplot(1,2,2); plot(th_dis, gmin, 'o-', th_dis, gdis, 's-', 'LineWidth', 1.3); grid on;
xlabel('\theta_0 [grados]'); ylabel('\gamma'); legend('\gamma_{min}', '\gamma de diseno', 'Location', 'northwest');
title('Nivel de atenuacion');
guardar(f, 'hinf_d01_ganancias.png');

%% 3) Escalon lineal de 15° y perturbacion de entrada de 10 duty: H-inf frente a LQR
% u = u0(r) - Ki xi - Kth e - Kw w,  e = th - r  ->  respuesta en las variables de desviacion
f = figure('Position', [100 100 1100 650]);
out('\nEscalon lineal de 15° (modelo exacto, con prealimentacion):\n');
angs = [45 90 150];
for j = 1:numel(angs)
    th = angs(j);
    [Ad, Bd] = planta_discreta(th, interp1(ths, kinc, th), p);
    K = interp1(th_dis, Ktab, th); Kl = interp1(L.th, [L.Kth L.Kw], th);
    g = interp1(ths, du0, th);
    % estado [xi, dth, w]; entradas [dr, d]; salidas [dth, du]
    Ah = [1 Ts 0; -Bd*K(1)  Ad - Bd*K(2:3)];
    Bh = [-Ts 0; Bd*(g + K(2))  Bd];
    sh = ss(Ah, Bh, [0 1 0; -K], [0 0; g + K(2) 0], Ts);
    Al = Ad - Bd*Kl;
    sl = ss(Al, [Bd*(g + Kl(1)) Bd], [1 0; -Kl], [0 0; g + Kl(1) 0], Ts);
    [yh, t] = step(15*sh(:,1), 3); yl = step(15*sl(:,1), t);
    [dh] = step(10*sh(:,2), t); dl = step(10*sl(:,2), t);
    ih = stepinfo(yh(:,1), t, 15, 'SettlingTimeThreshold', 0.02);
    il = stepinfo(yl(:,1), t, 15, 'SettlingTimeThreshold', 0.02);
    out('  th0 = %3d: H-inf Mp = %5.1f %%, ts = %.2f s, du pico = %5.1f | LQR Mp = %5.1f %%, ts = %.2f s, du pico = %5.1f\n', ...
        th, ih.Overshoot, ih.SettlingTime, max(abs(yh(:,2))), il.Overshoot, il.SettlingTime, max(abs(yl(:,2))));
    out('            perturbacion de 10 duty: H-inf desvio pico %.2f°, final %.2f° | LQR pico %.2f°, final %.2f°\n', ...
        max(abs(dh(:,1))), dh(end,1), max(abs(dl(:,1))), dl(end,1));
    subplot(2,3,j); plot(t, yh(:,1), t, yl(:,1), '--', 'LineWidth', 1.2); yline(15, 'k:'); grid on;
    title(sprintf('Escalon de 15° en %d°', th)); xlabel('t [s]'); ylabel('\delta\theta [°]');
    if j == 1, legend('H_\infty', 'LQR', 'Location', 'southeast'); end
    subplot(2,3,3+j); plot(t, dh(:,1), t, dl(:,1), '--', 'LineWidth', 1.2); yline(0, 'k:'); grid on;
    title(sprintf('Perturbacion de 10 duty en %d°', th)); xlabel('t [s]'); ylabel('\delta\theta [°]');
end
guardar(f, 'hinf_d02_escalon_perturbacion.png');

%% 4) Robustez: radio espectral con la planta perturbada (mismas esquinas que el LQR)
esq = struct('I', [0.86 1.16], 'b', [0.5 2], 'Ka', [0.8 1.2], 'mgd', [0.9 1.3]);
[gI, gb, gK, gm_] = ndgrid(esq.I, esq.b, esq.Ka, esq.mgd);
th_rob = 30:5:160;
peor = zeros(numel(th_rob), 2);
for i = 1:numel(th_rob)
    th = th_rob(i);
    K = interp1(th_dis, Ktab, th); Kl = interp1(L.th, [L.Kth L.Kw], th);
    for n = 1:numel(gI)
        fpl = struct('I', gI(n), 'b', gb(n), 'Ka', gK(n), 'mgd', gm_(n));
        [Ad, Bd] = planta_discreta(th, interp1(ths, kinc, th), p, fpl);
        Ah = [1 Ts 0; -Bd*K(1)  Ad - Bd*K(2:3)];
        peor(i, 1) = max(peor(i, 1), max(abs(eig(Ah))));
        peor(i, 2) = max(peor(i, 2), max(abs(eig(Ad - Bd*Kl))));
    end
end
f = figure('Position', [100 100 800 420]);
plot(th_rob, peor, 'o-', 'LineWidth', 1.3); hold on; yline(1, 'r--', 'limite de estabilidad');
grid on; xlabel('\theta_0 [grados]'); ylabel('max |polo| en el peor caso');
legend('H_\infty', 'LQR', 'Location', 'northwest');
title('Robustez: I \pm15 %, b x0.5-2, K_a \pm20 %, mgd -10/+30 % (16 combinaciones)');
guardar(f, 'hinf_d03_robustez.png');
out('\nRobustez (peor radio espectral, 16 esquinas): H-inf %.4f, LQR %.4f\n', max(peor(:,1)), max(peor(:,2)));
fclose(fid);

%% funciones locales
function [Ad, Bd, A, B] = planta_discreta(th0, kinc_th0, p, f)
    if nargin < 4, f = struct('I', 1, 'b', 1, 'Ka', 1, 'mgd', 1); end
    A = [0 1; -p.w2*f.mgd/f.I*cosd(th0)  -p.a*f.b/f.I];
    B = [0; kinc_th0*f.Ka/f.I];
    sd = c2d(ss(A, B, eye(2), 0), p.Ts, 'zoh');
    Ad = sd.A;
    Bd = sd.B;
end

function [A, B, Bw, C, D] = generalizada(th0, kinc_th0, p, w)
    % x+ = A x + B u + Bw d,  z = C x + D u,  x = [xi, e, w]
    [Ad, Bd] = planta_discreta(th0, kinc_th0, p);
    A = [1 p.Ts 0; zeros(2,1) Ad];
    B = [0; Bd];
    Bw = B * w.d_max;
    C = [diag([1/w.xi_max, 1/w.th_max, 1/w.w_max]); zeros(1,3)];
    D = [0; 0; 0; 1/w.u_max];
end

function K = hinf_estado(A, B, Bw, C, D, gamma)
    % juego de suma cero: min_u max_d sum |z|^2 - gamma^2 |d|^2 (C'D = 0)
    Bt = [B Bw];
    R = blkdiag(D'*D, -gamma^2 * eye(size(Bw, 2)));
    [X, Kt, ~, info] = idare(A, Bt, C'*C, R, [], []);
    if isempty(X) || info.Report > 1, K = []; return; end
    % condicion de existencia: gamma^2 I - Bw' X Bw > 0
    if min(eig(gamma^2*eye(size(Bw,2)) - Bw'*X*Bw)) <= 0, K = []; return; end
    K = Kt(1:size(B, 2), :);
end

function n = norma_lc(A, B, Bw, C, D, K, Ts)
    Acl = A - B*K;
    if max(abs(eig(Acl))) >= 1 - 1e-9, n = Inf; return; end
    n = norm(ss(Acl, Bw, C - D*K, 0, Ts), Inf);
end

function g = gamma_minimo(A, B, Bw, C, D)
    lo = 1e-3; hi = 1e4;
    for it = 1:60
        g = sqrt(lo*hi);
        K = hinf_estado(A, B, Bw, C, D, g);
        if isempty(K) || max(abs(eig(A - B*K))) >= 1, lo = g; else, hi = g; end
    end
    g = hi;
end
