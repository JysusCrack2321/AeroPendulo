% PID, H-infinito y MRAC indirecto sobre la misma planta de validacion (no lineal, saturacion p.u_max,
% retardo del empuje p.tau_m, ruido de sensores): senal de error y de control, windup, cambio de masa
% y tolerancia al retardo de la helice.
close all; clear;
aqui = fileparts(mfilename('fullpath'));
figs = fullfile(aqui, 'figuras'); if ~exist(figs, 'dir'), mkdir(figs); end
guardar = @(f, nombre) exportgraphics(f, fullfile(figs, nombre), 'Resolution', 150);
p = parametros();
fid = fopen(fullfile(aqui, 'resultados_comparacion.txt'), 'w');
out = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
ctrls = {ctrl_pid(), ctrl_lqr(), ctrl_hinf(), ctrl_mrac_ind()};
nombres = {'PID', 'LQR', 'H_\infty', 'MRAC indirecto'};
col = [0.00 0.45 0.74; 0.49 0.18 0.56; 0.85 0.33 0.10; 0.47 0.67 0.19];
val = struct('tau_m', p.tau_m);
out('Planta de validacion: u_max = %g duty, tau = %.2f s\n', p.u_max, p.tau_m);

%% 1) Secuencia de escalones 45 -> 135 -> 45: theta, error y control
secr = [45 90 120 135 120 90 45]; dur = 8;
rf = @(t) secr(min(floor(t/dur) + 1, numel(secr)));
T = dur*numel(secr);
f = figure('Position', [60 60 1100 850]);
out('\nSecuencia %s (8 s por escalon):\n', mat2str(secr));
out('  %-16s  RMS(e) [°]  |e| final [°]  Mp max [%%]  ts medio [s]  u saturada [%%]\n', 'controlador');
for j = 1:numel(ctrls)
    S = sim_aeropendulo(p, ctrls{j}, val, rf, T);
    [mp, ts] = metricas(S, secr, dur);
    tl = mod(S.t, dur);
    out('  %-16s  %9.2f  %12.2f  %10.1f  %11.2f  %13.1f\n', strrep(nombres{j}, '_\infty', '-inf'), rms(S.e(tl > 3)), ...
        mean(abs(S.e(tl > 7))), max(mp), mean(ts, 'omitnan'), 100*mean(S.u >= p.u_max | S.u <= 0));
    subplot(3,1,1); hold on; plot(S.t, S.y, 'Color', col(j,:), 'LineWidth', 1.1);
    subplot(3,1,2); hold on; plot(S.t, S.e, 'Color', col(j,:), 'LineWidth', 1.0);
    subplot(3,1,3); hold on; plot(S.t, S.u, 'Color', col(j,:), 'LineWidth', 0.9);
end
subplot(3,1,1); plot(S.t, S.r, 'k--'); grid on; ylabel('\theta [grados]'); legend([nombres, {'r'}], 'Location', 'south', 'Orientation', 'horizontal');
title(sprintf('Escalones sobre la planta de validacion (\\tau = %.2f s, u_{max} = %g duty)', p.tau_m, p.u_max));
subplot(3,1,2); grid on; ylabel('e = r - \theta [grados]'); ylim([-20 20]);
subplot(3,1,3); yline(p.u_max, 'r--', 'saturacion'); grid on; ylabel('u [duty]'); xlabel('t [s]');
guardar(f, 'comp_01_escalones_error_control.png');

%% 2) Windup: se sostiene el brazo 5 s (perturbacion de -35 duty) con r = 90 y luego se suelta
rfw = @(t) 90 + 0*t;
cw = struct('tau_m', p.tau_m, 'd_u', -35, 't_d', 3, 't_d_fin', 8);
f = figure('Position', [60 60 1100 700]);
pares = {ctrl_pid(true), ctrl_pid(false), 'PID'; ctrl_hinf(true), ctrl_hinf(false), 'H_\infty'};
out('\nWindup: brazo sostenido entre 3 y 8 s (-35 duty) con r = 90, luego se suelta:\n');
for i = 1:2
    Sa = sim_aeropendulo(p, pares{i,1}, cw, rfw, 25);
    Sn = sim_aeropendulo(p, pares{i,2}, cw, rfw, 25);
    v = Sa.t >= 8;
    out('  %-5s con anti-windup: sobrepaso tras soltar %5.1f grados, |e|<2 desde %5.2f s | sin anti-windup: sobrepaso %5.1f grados, |e|<2 desde %5.2f s\n', ...
        strrep(pares{i,3}, '_\infty', '-inf'), max(-Sa.e(v)), recupera(Sa), max(-Sn.e(v)), recupera(Sn));
    subplot(2,2,i);
    plot(Sa.t, Sa.y, Sn.t, Sn.y, '--', Sa.t, Sa.r, 'k:', 'LineWidth', 1.2); grid on; ylabel('\theta [grados]');
    yline(190, 'r-', 'corte del firmware (190)'); ylim([0 250]);
    xline([3 8], 'r:'); title(sprintf('%s: brazo sostenido entre 3 y 8 s', pares{i,3}));
    legend('con anti-windup', 'sin anti-windup', 'r', 'Location', 'southeast');
    subplot(2,2,2+i);
    plot(Sa.t, Sa.ul, Sn.t, Sn.ul, '--', 'LineWidth', 1.1); hold on; yline([0 p.u_max], 'r--');
    xline([3 8], 'r:'); grid on; ylabel('u sin saturar [duty]'); xlabel('t [s]'); ylim([-150 400]);
end
guardar(f, 'comp_02_windup.png');

%% 3) Cambio de masa en marcha (+3 g a 65 mm a los 15 s) con la referencia en 120
rfm = @(t) 90 + 30*(t >= 5);
cm = struct('tau_m', p.tau_m, 'm_add', 0.003, 'r_add', 0.065, 't_m', 15);
f = figure('Position', [60 60 1100 700]);
out('\nCambio de masa en marcha (+3 g a 65 mm en t = 15 s, r = 120):\n');
for j = 1:numel(ctrls)
    S = sim_aeropendulo(p, ctrls{j}, cm, rfm, 40);
    v = S.t > 15 & S.t < 40; tr = S.t > 30;
    out('  %-16s  desvio pico %6.2f grados, |e| medio en 30-40 s %5.2f grados, u saturada %4.1f %%\n', ...
        strrep(nombres{j}, '_\infty', '-inf'), max(abs(S.e(v))), mean(abs(S.e(tr))), 100*mean(S.u(v) >= p.u_max));
    subplot(2,1,1); hold on; plot(S.t, S.y, 'Color', col(j,:), 'LineWidth', 1.1);
    subplot(2,1,2); hold on; plot(S.t, S.u, 'Color', col(j,:), 'LineWidth', 0.9);
end
subplot(2,1,1); plot(S.t, S.r, 'k--'); xline(15, 'r-', '+3 g'); grid on; ylabel('\theta [grados]'); ylim([60 160]);
legend([nombres, {'r'}], 'Location', 'northwest'); title('Robustez: masa agregada con el lazo cerrado');
subplot(2,1,2); xline(15, 'r-'); yline(p.u_max, 'r--', 'saturacion'); grid on; ylabel('u [duty]'); xlabel('t [s]');
guardar(f, 'comp_03_cambio_masa.png');

%% 4) Tolerancia al retardo del empuje
taus = 0:0.02:0.20;
res = nan(numel(ctrls), numel(taus));
for j = 1:numel(ctrls)
    for i = 1:numel(taus)
        S = sim_aeropendulo(p, ctrls{j}, struct('tau_m', taus(i)), rf, T);
        res(j, i) = min(rms(S.e(mod(S.t, dur) > 3)), 30);
    end
end
f = figure('Position', [60 60 900 420]);
semilogy(taus, res', 'o-', 'LineWidth', 1.3); hold on;
patch([0.06 0.10 0.10 0.06], [0.05 0.05 30 30], [0.5 0.5 0.5], 'FaceAlpha', 0.15, 'EdgeColor', 'none');
grid on; xlabel('\tau del empuje [s]'); ylabel('RMS(e) [grados] (30 = inestable)'); ylim([0.05 30]);
legend([nombres, {'\tau real (acotado en banco)'}], 'Location', 'northwest');
title('Tolerancia al retardo de la helice');
guardar(f, 'comp_04_tolerancia_retardo.png');
out('\nTolerancia al retardo (RMS del error en grados; 30 = inestable):\n  tau   ');
out('%6.2f', taus); out('\n');
for j = 1:numel(ctrls), out('  %-6s', strrep(strtok(nombres{j}), '_\infty', '-inf')); out('%6.1f', res(j,:)); out('\n'); end

%% 5) Friccion seca (stiction) en el pivote
out('\nFriccion seca de 30 grados/s^2 en el pivote:\n');
for j = 1:numel(ctrls)
    S = sim_aeropendulo(p, ctrls{j}, struct('tau_m', p.tau_m, 'fc', 30), rf, T);
    out('  %-16s  |e| final medio %.2f grados\n', strrep(nombres{j}, '_\infty', '-inf'), mean(abs(S.e(mod(S.t, dur) > 7))));
end
fclose(fid);

function tr = recupera(S)
    fuera = find(S.t >= 8 & abs(S.e) >= 2, 1, 'last');
    if isempty(fuera), tr = 0; else, tr = S.t(fuera) - 8; end
end

function [mp, ts] = metricas(S, secr, dur)
    mp = nan(1, numel(secr) - 1); ts = mp;
    for k = 2:numel(secr)
        m = S.t >= (k-1)*dur & S.t < k*dur;
        y = S.y(m); t = S.t(m) - S.t(find(m, 1));
        i = stepinfo(y, t, secr(k), secr(k-1), 'SettlingTimeThreshold', 0.05);
        mp(k-1) = i.Overshoot; ts(k-1) = i.SettlingTime;
    end
end
