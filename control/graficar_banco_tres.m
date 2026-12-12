function graficar_banco_tres(nombre_fig)
% Ensayos de banco de la entrega 2 (control-unificado + panel.html), uno por controlador:
% fila 1 theta y referencia, fila 2 senal de control con la saturacion.
%   graficar_banco_tres                      -> control/figuras/banco_tres_controladores.png
if nargin < 1, nombre_fig = 'banco_tres_controladores.png'; end
aqui = fileparts(mfilename('fullpath'));
datos = fullfile(aqui, '..', 'procesamiento', 'datos');
patrones = {'aeropendulo_pid_*.csv', 'aeropendulo_hinf_*.csv', 'aeropendulo_mrac*.csv'};
nombres = {'PID', 'H_\infty', 'MRAC ind.'};
col = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19];
umax = 255;
f = figure('Position', [60 60 1400 560]);
for j = 1:3
    d = dir(fullfile(datos, patrones{j}));
    [~, i] = max([d.datenum]);
    T = readtable(fullfile(d(i).folder, d(i).name));
    t = T.t_ms / 1000;
    e = T.ref - T.theta;

    ax1 = subplot(2, 3, j); hold on; grid on;
    plot(t, T.ref, 'k--', 'LineWidth', 1);
    plot(t, T.theta, 'Color', col(j, :), 'LineWidth', 1.3);
    yline(190, 'r:', 'corte');
    ylim([-5 200]); ylabel('\theta [grados]');
    title(nombres{j});
    if j == 1, legend('r', '\theta', 'Location', 'northwest'); end

    ax2 = subplot(2, 3, j + 3); hold on; grid on;
    plot(t, T.u, 'Color', col(j, :), 'LineWidth', 0.9);
    yline(umax, 'r--', 'saturacion');
    ylim([-5 270]); ylabel('u [duty]'); xlabel('t [s]');
    linkaxes([ax1 ax2], 'x'); xlim([0 t(end)]);

    fprintf('%s: %s, %.1f s, |e| medio con |e|<5: %.2f grados, u max %.1f\n', nombres{j}, d(i).name, ...
        t(end), mean(abs(e(abs(e) < 5))), max(T.u));
end
exportgraphics(f, fullfile(aqui, 'figuras', nombre_fig), 'Resolution', 200);
close(f);
end
