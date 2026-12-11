function graficar_banco(archivo, nombre_fig)
% Grafica un ensayo de banco (CSV de monitor.py / control-unificado, o de monitor_pid.py con el LQR):
% theta y referencia, error e = r - theta y senal de control con la saturacion; marca los cambios de controlador.
%   graficar_banco('procesamiento/datos/unificado_20261214_101500.csv')
%   graficar_banco(archivo, 'banco_demo.png')     -> control/figuras/banco_demo.png
aqui = fileparts(mfilename('fullpath'));
if nargin < 1
    d = dir(fullfile(aqui, '..', 'procesamiento', 'datos', 'unificado_*.csv'));
    [~, i] = max([d.datenum]);
    archivo = fullfile(d(i).folder, d(i).name);
end
[~, base] = fileparts(archivo);
if nargin < 2, nombre_fig = ['banco_' base '.png']; end
lineas = readlines(archivo);
umax = 102;
k = find(startsWith(lineas, '#K'), 1);
if ~isempty(k)
    tok = regexp(lineas(k), 'U_MAX=(\d+)', 'tokens', 'once');
    if ~isempty(tok), umax = str2double(tok{1}); end
end
cab = find(startsWith(lineas, 't_ms'), 1);
cols = split(lineas(cab), ',');
datos = lineas(cab+1:end);
datos = datos(strlength(datos) > 0 & ~startsWith(datos, '#'));
M = str2double(split(datos, ','));
M = M(all(~isnan(M(:, 1:4)), 2), :);
tm = M(:, 1) / 1000;
salto = [0; diff(tm)];
salto(salto < 0) = 0.01;
t = cumsum(salto);
r = M(:, strcmp(cols, 'ref')); y = M(:, strcmp(cols, 'theta')); u = M(:, strcmp(cols, 'u'));
ic = find(strcmp(cols, 'ctrl'));
if isempty(ic), c = ones(size(t)); else, c = M(:, ic); end
nombres = {'PID', 'H_\infty', 'MRAC ind.'};
col = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19];
e = r - y;
f = figure('Position', [80 80 1000 760]);
ax = gobjects(3, 1);
for s = 1:3, ax(s) = subplot(3, 1, s); hold on; grid on; end
cambios = [1; find(diff(c) ~= 0) + 1; numel(t) + 1];
for j = 1:numel(cambios) - 1
    m = cambios(j):cambios(j+1) - 1;
    if isempty(ic), cc = [0.49 0.18 0.56]; et = 'LQR'; else, cc = col(c(m(1)) + 1, :); et = nombres{c(m(1)) + 1}; end
    plot(ax(1), t(m), y(m), 'Color', cc, 'LineWidth', 1.2);
    plot(ax(2), t(m), e(m), 'Color', cc, 'LineWidth', 1);
    plot(ax(3), t(m), u(m), 'Color', cc, 'LineWidth', 0.9);
    if j > 1
        for s = 1:3, xline(ax(s), t(m(1)), 'k:'); end
    end
    text(ax(1), t(m(1)), max(r) + 8, et, 'Color', cc, 'FontWeight', 'bold');
end
plot(ax(1), t, r, 'k--'); ylabel(ax(1), '\theta [grados]'); ylim(ax(1), [min(y) - 5, max(r) + 15]);
title(ax(1), strrep(base, '_', '\_'));
ylabel(ax(2), 'e = r - \theta [grados]'); ylim(ax(2), [-15 15]);
yline(ax(3), umax, 'r--', 'saturacion'); ylabel(ax(3), 'u [duty]'); xlabel(ax(3), 't [s]');
linkaxes(ax, 'x');
exportgraphics(f, fullfile(aqui, 'figuras', nombre_fig), 'Resolution', 150);
asent = abs(e) < 5;
fprintf('%s: %.1f s, |e| medio con |e|<5: %.2f grados, u saturada %.1f %%\n', base, t(end), mean(abs(e(asent))), 100*mean(u >= umax));
end
