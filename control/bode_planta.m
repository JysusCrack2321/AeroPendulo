% Bode de la planta linealizada en varios puntos de operacion, con el ancho de banda marcado.
%   G(s) = k(th0) / (s^2 + a s + w2 cos(th0))      entrada: duty, salida: grados
% Ancho de banda = frecuencia donde |G| cae 3 dB respecto a la ganancia en DC.
%   th0 < 90: planta estable, el ancho de banda esta bien definido (marca rellena).
%   th0 = 90: hay un integrador, la ganancia en DC es infinita y no hay ancho de banda.
%   th0 > 90: planta inestable; la marca (hueca) solo indica donde |G| cae 3 dB.
close all; clear;
aqui = fileparts(mfilename('fullpath'));
figs = fullfile(aqui, 'figuras'); if ~exist(figs, 'dir'), mkdir(figs); end
p = parametros();
s = tf('s');

angs = [0 45 90 120 135];
w = logspace(-1, 2.5, 4000);
col = lines(numel(angs));

f = figure('Position', [100 100 1000 720]);
axM = subplot(2,1,1); hold on; set(axM, 'XScale', 'log');
axF = subplot(2,1,2); hold on; set(axF, 'XScale', 'log');

fprintf('  th0   k(th0)   G(0) [dB]   wB [rad/s]   fB [Hz]   polos\n');
for i = 1:numel(angs)
    th = angs(i);

    % punto de operacion F(u0) R = m g d sin(th0) y ganancia incremental k = F'(u0) R / I
    c = p.Fcuad; c(3) = c(3) - p.mgd*sind(th)/p.R;
    rr = roots(c); rr = rr(imag(rr) == 0 & rr >= 0 & rr <= 400);
    u0 = min(rr);
    k = (2*p.Fcuad(1)*u0 + p.Fcuad(2)) * p.R / p.I * 180/pi;

    c0 = p.w2*cosd(th);
    G = k / (s^2 + p.a*s + c0);
    [mag, fase] = bode(G, w);
    mag = 20*log10(squeeze(mag)); fase = squeeze(fase);
    pol = roots([1 p.a c0]);

    % ancho de banda: ultimo cruce por (ganancia DC - 3 dB)
    if abs(c0) < 1e-9
        dc = Inf; wB = NaN;
        nombre = sprintf('\\theta_0 = %d°: integrador, sin ancho de banda', th);
    else
        dc = 20*log10(k/abs(c0));
        j = find(mag >= dc - 3, 1, 'last');
        wB = interp1(mag(j:j+1), w(j:j+1), dc - 3);
        if c0 > 0, estado = ''; else, estado = ' (inestable)'; end
        nombre = sprintf('\\theta_0 = %d°: \\omega_B = %.1f rad/s = %.2f Hz%s', th, wB, wB/(2*pi), estado);
    end
    fprintf('  %3d   %6.1f   %9.1f   %10.2f   %7.2f   %s\n', th, k, dc, wB, wB/(2*pi), mat2str(round(pol.', 2)));

    plot(axM, w, mag, 'Color', col(i,:), 'LineWidth', 1.4, 'DisplayName', nombre);
    plot(axF, w, fase, 'Color', col(i,:), 'LineWidth', 1.4);
    if ~isnan(wB)
        if c0 > 0, relleno = col(i,:); else, relleno = 'w'; end
        plot(axM, wB, dc - 3, 'o', 'Color', col(i,:), 'MarkerFaceColor', relleno, ...
            'MarkerSize', 8, 'LineWidth', 1.4, 'HandleVisibility', 'off');
        xline(axM, wB, ':', 'Color', col(i,:), 'LineWidth', 1.1, 'HandleVisibility', 'off');
        xline(axF, wB, ':', 'Color', col(i,:), 'LineWidth', 1.1);
    end
end

grid(axM, 'on'); ylabel(axM, '|G| [dB]  (grados/duty)'); xlim(axM, w([1 end]));
title(axM, 'Bode de la planta G(s) y ancho de banda (-3 dB respecto a DC)');
legend(axM, 'Location', 'southwest');
grid(axF, 'on'); ylabel(axF, 'fase [grados]'); xlabel(axF, '\omega [rad/s]'); xlim(axF, w([1 end]));

exportgraphics(f, fullfile(figs, 'bode_planta.png'), 'Resolution', 150);
