% Efecto de la saturacion del actuador: sin saturacion (u sin limite superior), saturacion completa (255)
% y la saturacion reducida de las pruebas (102, 40 %); windup con y sin anti-windup.
close all; clear;
aqui = fileparts(mfilename('fullpath'));
figs = fullfile(aqui, 'figuras'); if ~exist(figs, 'dir'), mkdir(figs); end
guardar = @(f, nombre) exportgraphics(f, fullfile(figs, nombre), 'Resolution', 150);
p0 = parametros();
fid = fopen(fullfile(aqui, 'resultados_saturacion.txt'), 'w');
out = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
sats = [Inf 255 102];
nsat = {'sin saturacion', 'saturacion 255', 'saturacion 102 (40 %)'};
csat = [0.10 0.10 0.10; 0.00 0.45 0.74; 0.85 0.33 0.10];
ctrls = {@() ctrl_pid(), @() ctrl_lqr(), @() ctrl_hinf(), @() ctrl_mrac_ind()};
nombres = {'PID', 'LQR', 'H_\infty', 'MRAC indirecto'};

%% 1) Escalon grande 30 -> 135 -> 45 con los tres actuadores
rf = @(t) 30 + 105*(t >= 1 & t < 11) + 15*(t >= 11);
T = 20;
f = figure('Position', [40 40 1200 1050]);
out('Escalon 30 -> 135 (t = 1 s) -> 45 (t = 11 s)\n');
out('  %-15s %-22s  Mp [%%]  ts [s]  u pedida max  u aplicada max  t saturada [s]  |e| final\n', 'controlador', 'actuador');
for j = 1:numel(ctrls)
    for i = 1:numel(sats)
        p = p0; p.u_max = sats(i);
        S = sim_aeropendulo(p, ctrls{j}(), struct(), rf, T);
        m = S.t >= 1 & S.t < 11;
        inf1 = stepinfo(S.y(m), S.t(m) - 1, 135, 30, 'SettlingTimeThreshold', 0.02);
        tsat = p.Ts * sum(S.ul > min(p.u_max, 1e9) | S.ul < 0);
        out('  %-15s %-22s  %6.1f  %6.2f  %12.0f  %14.0f  %14.2f  %8.2f\n', strrep(nombres{j}, '_\infty', '-inf'), nsat{i}, ...
            inf1.Overshoot, inf1.SettlingTime, max(S.ul), max(S.u), tsat, mean(abs(S.e(S.t > 18))));
        subplot(numel(ctrls), 2, 2*j - 1); hold on;
        plot(S.t, S.y, 'Color', csat(i,:), 'LineWidth', 1.2);
        subplot(numel(ctrls), 2, 2*j); hold on;
        plot(S.t, S.u, 'Color', csat(i,:), 'LineWidth', 1.0);
    end
    subplot(numel(ctrls), 2, 2*j - 1); plot(S.t, S.r, 'k--'); grid on; ylabel('\theta [grados]'); title(nombres{j});
    ylim([0 180]);
    if j == 1, legend([nsat, {'r'}], 'Location', 'southeast', 'FontSize', 7); end
    subplot(numel(ctrls), 2, 2*j); yline([102 255], ':', {'102', '255'}); grid on; ylabel('u [duty]'); title([nombres{j} ': senal de control']);
    ylim([0 600]);
end
subplot(numel(ctrls), 2, 2*numel(ctrls) - 1); xlabel('t [s]');
subplot(numel(ctrls), 2, 2*numel(ctrls)); xlabel('t [s]');
guardar(f, 'sat_01_escalon_actuadores.png');

%% 2) Windup: brazo sostenido a mano en 45 grados entre 3 y 9 s con r = 90, luego se suelta
cw = struct('sost', [3 9 45]);
rfw = @(t) 90 + 0*t;
f = figure('Position', [40 40 1200 800]);
out('\nWindup: brazo sostenido a mano en 45 grados entre 3 y 9 s con r = 90, luego se suelta\n');
out('  %-6s %-22s  anti-windup   sobrepaso tras soltar [grados]   vuelve a |e|<2 en [s]   integral maxima\n', 'ctrl', 'actuador');
pares = {@ctrl_pid, 'PID', 2; @ctrl_hinf, 'H_\infty', 2};
for k = 1:2
    for i = 1:numel(sats)
        p = p0; p.u_max = sats(i);
        for aw = [true false]
            S = sim_aeropendulo(p, pares{k,1}(aw), cw, rfw, 25);
            v = S.t >= 9;
            fuera = find(v & abs(S.e) >= 2, 1, 'last');
            if isempty(fuera), tr = 0; else, tr = S.t(fuera) - 9; end
            out('  %-6s %-22s  %-11s  %30.1f  %22.2f  %15.1f\n', strrep(pares{k,2}, '_\infty', '-inf'), nsat{i}, ...
                string(aw), max(-S.e(v)), tr, max(abs(S.extra(:, pares{k,3}))));
            if isinf(sats(i)) && ~aw, continue; end
            subplot(2, 2, k); hold on;
            estilo = '-'; if ~aw, estilo = '--'; end
            plot(S.t, S.y, estilo, 'Color', csat(i,:), 'LineWidth', 1.1);
            subplot(2, 2, 2 + k); hold on;
            plot(S.t, S.ul, estilo, 'Color', csat(i,:), 'LineWidth', 1.0);
        end
    end
    subplot(2, 2, k); plot(S.t, S.r, 'k:'); yline(190, 'r-', 'corte del firmware'); xline([3 9], 'r:');
    grid on; ylim([0 250]); ylabel('\theta [grados]'); title(sprintf('%s: brazo sostenido en 45 grados entre 3 y 9 s', pares{k,2}));
    if k == 1
        legend({'sin saturacion', '255 con anti-windup', '255 sin anti-windup', '102 con anti-windup', '102 sin anti-windup'}, ...
            'Location', 'southeast', 'FontSize', 7);
    end
    subplot(2, 2, 2 + k); yline([102 255], ':', {'102', '255'}); xline([3 9], 'r:'); grid on;
    ylim([-200 800]); ylabel('u sin saturar [duty]'); xlabel('t [s]');
end
guardar(f, 'sat_02_windup.png');
fclose(fid);
