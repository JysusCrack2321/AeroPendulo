% MRAC del aeropendulo con base en el LQR (Unidad 4: adaptativo frente a controlador fijo).
%   I th'' = F(u) R - m g d sin(th) - b th'      th en grados desde colgado
% Modelo de referencia: el lazo cerrado del LQR sobre la planta nominal linealizada en r,
%   xm = [thm - r, wm],   xm' = Am(r) xm,   Am = A - B K_lqr(r)
% Ley de control: LQR nominal + termino adaptativo de incertidumbre acoplada,
%   u = u0(r) - K_lqr(r) x - kh' phi,    x = [th - r, w],   phi = [th - r, w, 1]
% Ley de adaptacion (Lyapunov, V = eps' P eps + lambda kt' G^-1 kt, Am' P + P Am = -Q):
%   kh' = G phi (eps' P B),   eps = [th - thm, w - wm]
% con zona muerta en eps' P B, congelada con u saturada, kh acotado (proyeccion simple) y fuga sigma.
close all; clear;
aqui = fileparts(mfilename('fullpath'));
figs = fullfile(aqui, 'figuras'); if ~exist(figs, 'dir'), mkdir(figs); end
guardar = @(f, nombre) exportgraphics(f, fullfile(figs, nombre), 'Resolution', 150);
p = parametros();
Ts = p.Ts;
fid = fopen(fullfile(aqui, 'resultados_mrac.txt'), 'w');
out = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

% sintonia de la adaptacion
M.Q = diag([1/10^2, 1/90^2]);        % Lyapunov (mismo Bryson que el LQR)
M.gamma = [1, 0.02, 100];            % ganancias de adaptacion sobre [th - r, w, 1]
M.zona = 3e-3;                       % zona muerta en |eps' P B| (~ruido: 0.4° de encoder y 3 °/s de giroscopio)
M.sigma = 0.005;                     % fuga [1/s]
M.kmax = [3, 0.3, 60];               % cota de |kh| por componente

%% 1) Punto de operacion, LQR y modelo de referencia (programados por r)
ths = 0:1:180;
u0 = zeros(size(ths)); kinc = u0;
for k = 1:numel(ths)
    c = p.Fcuad; c(3) = c(3) - p.mgd * sind(ths(k)) / p.R;
    rr = roots(c); rr = rr(imag(rr) == 0 & rr >= 0 & rr <= p.u_max);
    u0(k) = min(rr);
    kinc(k) = (2*p.Fcuad(1)*u0(k) + p.Fcuad(2)) * p.R / p.I * 180/pi;
end
L = load(fullfile(aqui, 'lqr_ganancias.mat'));
th_dis = L.th(:).';
Amd = zeros(numel(th_dis), 4); PB = zeros(numel(th_dis), 2);
out('MRAC con modelo de referencia = lazo cerrado LQR\n');
out('  th0    Kth     Kw     polos del modelo [1/s]        PB = P B\n');
for i = 1:numel(th_dis)
    th = th_dis(i);
    A = [0 1; -p.w2*cosd(th) -p.a];
    B = [0; interp1(ths, kinc, th)];
    K = [L.Kth(i) L.Kw(i)];
    Am = A - B*K;
    P = lyap(Am', M.Q);
    PB(i, :) = (P*B).';
    sd = c2d(ss(Am, zeros(2,1), eye(2), 0), Ts, 'zoh');
    Amd(i, :) = reshape(sd.A.', 1, 4);          % [a11 a12 a21 a22]
    pm = eig(Am);
    out('  %3d  %6.3f  %6.3f   %-28s  [%.3e %.3e]\n', th, K, ...
        strjoin(arrayfun(@(z) sprintf('%.1f%+.1fi', real(z), imag(z)), pm.', 'UniformOutput', false), ' '), PB(i, :));
end
R.th = th_dis(:); R.Kth = L.Kth(:); R.Kw = L.Kw(:); R.Amd = Amd; R.PB = PB;
R.r_u0 = ths(:); R.u0 = u0(:); R.Ts = Ts;
R.gamma = M.gamma; R.zona = M.zona; R.sigma = M.sigma; R.kmax = M.kmax;
save(fullfile(aqui, 'mrac_ganancias.mat'), '-struct', 'R');
out('  -> mrac_ganancias.mat (lo lee firmware/control-mrac/generar_ganancias.py)\n');
out('Adaptacion: gamma = %s, zona muerta = %g, sigma = %g 1/s, |kh| <= %s\n', ...
    mat2str(M.gamma), M.zona, M.sigma, mat2str(M.kmax));

%% 2) Simulacion no lineal: LQR fijo frente a MRAC con la planta cambiada
sec_ref = [45 90 120 150 120 90 45];
sec_dur = 6 * ones(size(sec_ref));
casos = {struct('mgd', 1.0, 'Ka', 1.0), 'nominal';
         struct('mgd', 1.3, 'Ka', 1.0), 'masa: mgd +30 %';
         struct('mgd', 1.0, 'Ka', 0.8), 'empuje -20 %';
         struct('mgd', 1.3, 'Ka', 0.8), 'mgd +30 % y empuje -20 %'};
f = figure('Position', [50 50 1300 850]);
out('\nSimulacion no lineal, secuencia %s (6 s cada uno); error RMS |th - r| tras 2 s de cada escalon:\n', mat2str(sec_ref));
out('  %-28s  LQR rms   MRAC rms   LQR e_ss(ultimo s)   MRAC e_ss(ultimo s)\n', 'caso');
for c = 1:size(casos, 1)
    [t, rL, yL, uL] = simular(p, ths, u0, R, M, casos{c,1}, sec_ref, sec_dur, false);
    [~, ~, yM, uM, ym, kh] = simular(p, ths, u0, R, M, casos{c,1}, sec_ref, sec_dur, true);
    tl = mod(t, 6); msk = tl > 2; fin = tl > 5;
    out('  %-28s  %7.2f   %7.2f      %7.2f              %7.2f\n', casos{c,2}, rms(yL(msk) - rL(msk)), ...
        rms(yM(msk) - rL(msk)), mean(abs(yL(fin) - rL(fin))), mean(abs(yM(fin) - rL(fin))));
    subplot(4, 2, 2*c - 1);
    plot(t, rL, 'k--', t, yL, t, yM, t, ym, ':', 'LineWidth', 1.1); grid on; ylabel('\theta [°]');
    title(casos{c,2});
    if c == 1, legend('r', 'LQR', 'MRAC', '\theta_m (modelo)', 'Location', 'southeast'); end
    subplot(4, 2, 2*c);
    yyaxis left; plot(t, uL, t, uM, 'LineWidth', 1); ylabel('u [duty]');
    yyaxis right; plot(t, kh(:, 3), 'LineWidth', 1.2); ylabel('k_3 (sesgo) [duty]'); grid on;
    if c == 1, legend('u LQR', 'u MRAC', 'k_3 MRAC', 'Location', 'northwest'); end
end
xlabel('t [s]');
guardar(f, 'mrac_d01_lqr_vs_mrac.png');
fclose(fid);

%% funciones locales
function [t, rv, y, uv, ymv, khv] = simular(p, ths, u0, R, M, f, sec_ref, sec_dur, adaptativo)
    N = round(sum(sec_dur) / p.Ts);
    t = (0:N-1).' * p.Ts;
    rv = zeros(N, 1); y = rv; uv = rv; ymv = rv; khv = zeros(N, 3);
    tc = cumsum(sec_dur);
    x = [sec_ref(1); 0];                   % arranca quieto en la primera referencia
    xm = x; kh = zeros(3, 1);
    I = p.I; a = p.a; rAnt = NaN;
    for k = 1:N
        r = sec_ref(find(t(k) < tc, 1));
        if r ~= rAnt                          % tablas interpoladas solo al cambiar la referencia
            rAnt = r;
            Kth = interp1(R.th, R.Kth, r, 'linear', 'extrap'); Kw = interp1(R.th, R.Kw, r, 'linear', 'extrap');
            u0r = interp1(ths, u0, r);
            pb = interp1(R.th, R.PB, r, 'linear', 'extrap');
            Am = reshape(interp1(R.th, R.Amd, r, 'linear', 'extrap'), 2, 2).';
        end
        e = x(1) - r; w = x(2);
        phi = [e; w; 1];
        uLibre = u0r - Kth*e - Kw*w - adaptativo * (kh.' * phi);
        u = min(max(uLibre, 0), p.u_max);
        if adaptativo
            s = pb * (x - xm);
            libre = uLibre > 0 && uLibre < p.u_max;
            if abs(s) > M.zona && libre
                kh = kh + p.Ts * (M.gamma(:) .* phi * s);
            end
            kh = kh - p.Ts * M.sigma * kh;
            kh = min(max(kh, -M.kmax(:)), M.kmax(:));
            dm = Am * [xm(1) - r; xm(2)];
            xm = [dm(1) + r; dm(2)];
        end
        rv(k) = r; y(k) = x(1); uv(k) = u; ymv(k) = xm(1); khv(k, :) = kh.';
        % planta no lineal (RK4, 10 subpasos)
        F = f.Ka * max(polyval(p.Fcuad, u), 0);
        c1 = F*p.R / I * 180/pi; c2 = p.mgd*f.mgd / I * 180/pi;
        h = p.Ts / 10;
        for j = 1:10
            k1 = [x(2); c1 - c2*sind(x(1)) - a*x(2)];
            z = x + h/2*k1; k2 = [z(2); c1 - c2*sind(z(1)) - a*z(2)];
            z = x + h/2*k2; k3 = [z(2); c1 - c2*sind(z(1)) - a*z(2)];
            z = x + h*k3;   k4 = [z(2); c1 - c2*sind(z(1)) - a*z(2)];
            x = x + h/6 * (k1 + 2*k2 + 2*k3 + k4);
        end
    end
end
