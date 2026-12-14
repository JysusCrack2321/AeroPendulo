% Compara PID, H-infinito y MRAC en graficas de barras para:
%   1) Pruebas reales en banco (CSVs del 2026-12-12)
%   2) Modelos de Simulink (aeropendulo_pid, aeropendulo_hinf, aeropendulo_mrac)
% Metricas: tiempo de establecimiento (ts), |error estacionario| (|ess|) y saturacion / u_max.
close all; clear;
aqui = fileparts(mfilename('fullpath'));
figs = fullfile(aqui, 'figuras'); if ~exist(figs, 'dir'), mkdir(figs); end
datosDir = fullfile(aqui, '..', 'procesamiento', 'datos');

%% 1) PRUEBAS REALES EN BANCO (CSV)
archivos = {
    'PID',  fullfile(datosDir, 'aeropendulo_pid_2026-12-12-01-49-04.csv');
    'Hinf', fullfile(datosDir, 'aeropendulo_hinf_2026-12-12-01-50-23.csv');
    'MRAC', fullfile(datosDir, 'aeropendulo_mrac2026-12-12-01-53-52.csv');
};

resBanco = struct();
for k = 1:3
    T = readtable(archivos{k, 2}, 'CommentStyle', '#');
    t = (T.t_ms - T.t_ms(1)) / 1000;
    r = T.ref; y = T.theta; u = T.u; ul = T.u_libre;
    [ang, ts, ess, umax, satPct] = metricas_trayectoria(t, r, y, u, ul);
    resBanco(k).nombre = archivos{k, 1};
    resBanco(k).ang = ang;
    resBanco(k).ts = ts;
    resBanco(k).ess = ess;
    resBanco(k).umax = umax;
    resBanco(k).satPct = satPct;
end

% Alinear por los angulos objetivo presentes (20, 40, ..., 160)
angTodos = unique([resBanco(1).ang; resBanco(2).ang; resBanco(3).ang]);
angTodos = angTodos(angTodos >= 15);
nA = numel(angTodos);
tsB = nan(nA, 3); essB = nan(nA, 3); umaxB = nan(nA, 3); satB = nan(nA, 3);
for k = 1:3
    for i = 1:nA
        j = find(abs(resBanco(k).ang - angTodos(i)) < 1.5, 1);
        if ~isempty(j)
            tsB(i, k) = resBanco(k).ts(j);
            essB(i, k) = resBanco(k).ess(j);
            umaxB(i, k) = resBanco(k).umax(j);
            satB(i, k) = resBanco(k).satPct(j);
        end
    end
end

disp('=== BANCO (CSV 2026-12-12): Promedios globales ===');
for k = 1:3
    fprintf('%-4s -> ts medio=%.2f s | |ess| medio=%.2f deg | u_max=%.1f duty | sat=%.2f%%\n', ...
        resBanco(k).nombre, mean(tsB(:,k), 'omitnan'), mean(essB(:,k), 'omitnan'), ...
        max(umaxB(:,k), [], 'omitnan'), mean(satB(:,k), 'omitnan'));
end

f1 = figure('Position', [80 60 1200 820]);
cols = [0.45 0.45 0.50; 0.12 0.47 0.71; 0.85 0.33 0.10];
etqB = arrayfun(@(a) sprintf('%d°', round(a)), angTodos, 'UniformOutput', false);

subplot(3,1,1);
b = bar(tsB); for k=1:3, b(k).FaceColor = cols(k,:); end
grid on; set(gca, 'XTick', 1:nA, 'XTickLabel', etqB);
ylabel('t_s [s]'); title('Banco (CSV reales): Tiempo de establecimiento (banda \pm3°)');
legend('PID', 'H_\infty', 'MRAC (solo hasta 119°)', 'Location', 'northwest');

subplot(3,1,2);
b = bar(essB); for k=1:3, b(k).FaceColor = cols(k,:); end
grid on; set(gca, 'XTick', 1:nA, 'XTickLabel', etqB);
ylabel('|e_{ss}| [grados]'); title('Banco (CSV reales): Error en estado estacionario (últimos 1.5 s)');

subplot(3,1,3);
b = bar(umaxB); for k=1:3, b(k).FaceColor = cols(k,:); end
hold on; yline(255, 'r--', 'Saturacion 255');
grid on; set(gca, 'XTick', 1:nA, 'XTickLabel', etqB);
ylabel('u_{max} [duty]'); xlabel('Escalon objetivo [grados]');
title('Banco (CSV reales): Pico de PWM (u_{max}) y saturacion (sat<=0: PID 0.54%, Hinf 0%, MRAC 0.60%)');

exportgraphics(f1, fullfile(figs, 'comparacion_barras_banco.png'), 'Resolution', 150);

%% 2) SIMULACION EN SIMULINK
mdls = {'PID', 'aeropendulo_pid'; 'Hinf', 'aeropendulo_hinf'; 'MRAC', 'aeropendulo_mrac'};
p = parametros();
tsS = []; essS = []; umaxS = []; satS = []; etqS = {};
for k = 1:3
    out = sim(mdls{k, 2});
    close_system(mdls{k, 2}, 0);
    t = out.y_sl.Time; y = squeeze(out.y_sl.Data);
    r = interp1(out.r_sl.Time, squeeze(out.r_sl.Data), t, 'previous', 'extrap');
    u = interp1(out.u_sl.Time, squeeze(out.u_sl.Data), t, 'previous', 'extrap');
    M = metricas_escalones(t, r, y, u);
    if k == 1
        nS = height(M);
        tsS = nan(nS, 3); essS = nan(nS, 3); umaxS = nan(nS, 3); satS = nan(nS, 3);
        etqS = arrayfun(@(a, b) sprintf('%d→%d°', round(a), round(b)), M.desde, M.hasta, 'UniformOutput', false);
    end
    tsS(:, k) = M.ts_s;
    essS(:, k) = abs(M.ess_grados);
    umaxS(:, k) = M.u_max;
    % Porcentaje de tiempo saturado en cada escalon
    ini = [1; find(abs(diff(r)) > 1e-6) + 1];
    fin = [ini(2:end) - 1; numel(t)];
    for i = 1:nS
        ui = u(ini(i):fin(i));
        satS(i, k) = 100 * mean(ui >= p.u_max - 1e-3 | ui <= 1e-3);
    end
end

disp('=== SIMULINK: Promedios globales ===');
for k = 1:3
    tsFin = tsS(:, k); tsFin = tsFin(isfinite(tsFin));
    fprintf('%-4s -> ts medio=%.2f s (inf=%d) | |ess| medio=%.3f deg | u_max=%.1f duty | sat=%.2f%%\n', ...
        mdls{k, 1}, mean(tsFin), sum(~isfinite(tsS(:, k))), mean(essS(:, k)), max(umaxS(:, k)), mean(satS(:, k)));
end

% Reemplazar Inf (PID en 135->150 no establece en 10s) por 10s para graficar y anotarlo
tsPlot = tsS; tsPlot(~isfinite(tsPlot)) = 10;

f2 = figure('Position', [100 80 1200 820]);
subplot(3,1,1);
b = bar(tsPlot); for k=1:3, b(k).FaceColor = cols(k,:); end
grid on; set(gca, 'XTick', 1:nS, 'XTickLabel', etqS);
ylabel('t_s [s]'); title('Simulink: Tiempo de establecimiento (PID en 135→150° no establece en 10 s)');
legend('PID', 'H_\infty', 'MRAC', 'Location', 'northwest');

subplot(3,1,2);
b = bar(essS); for k=1:3, b(k).FaceColor = cols(k,:); end
grid on; set(gca, 'XTick', 1:nS, 'XTickLabel', etqS);
ylabel('|e_{ss}| [grados]'); title('Simulink: Error en estado estacionario |e_{ss}|');

subplot(3,1,3);
b = bar(umaxS); for k=1:3, b(k).FaceColor = cols(k,:); end
hold on; yline(255, 'r--', 'Saturacion 255');
grid on; set(gca, 'XTick', 1:nS, 'XTickLabel', etqS);
ylabel('u_{max} [duty]'); xlabel('Escalon [grados]');
title('Simulink: Pico de PWM (u_{max}) y % de tiempo saturado (0 o 255)');

exportgraphics(f2, fullfile(figs, 'comparacion_barras_simulink.png'), 'Resolution', 150);

function [ang, ts, ess, umax, satPct] = metricas_trayectoria(t, r, y, u, ul)
    % Detecta plateaus donde ref esta quieto (>= 0.8 s)
    dr = abs(diff(r));
    quieto = [true; dr < 1e-3];
    d = diff([false; quieto; false]);
    iniP = find(d == 1); finP = find(d == -1) - 1;
    valid = (t(finP) - t(iniP)) >= 0.8;
    iniP = iniP(valid); finP = finP(valid);
    n = numel(iniP);
    ang = nan(n,1); ts = nan(n,1); ess = nan(n,1); umax = nan(n,1); satPct = nan(n,1);
    for i = 1:n
        if i == 1
            idx0 = 1;
        else
            idx0 = finP(i-1) + 1;
        end
        idx1 = finP(i);
        tk = t(idx0:idx1) - t(idx0);
        yk = y(idx0:idx1);
        rk = r(idx1);
        uk = u(idx0:idx1);
        ulk = ul(idx0:idx1);
        ang(i) = round(rk);
        fuera = find(abs(yk - rk) > 3.0, 1, 'last');
        if isempty(fuera)
            ts(i) = 0;
        elseif fuera == numel(yk)
            ts(i) = NaN;
        else
            ts(i) = tk(fuera + 1);
        end
        cola = tk >= tk(end) - 1.5;
        ess(i) = abs(mean(rk - yk(cola)));
        umax(i) = max(uk);
        satPct(i) = 100 * mean(ulk >= 255 | ulk <= 0);
    end
end
