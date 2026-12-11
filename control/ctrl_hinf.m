function c = ctrl_hinf(antiwindup)
% H-infinito por realimentacion de estado con integrador (firmware control-hinf, ganancias de diseno_hinf.m)
if nargin < 1, antiwindup = true; end
H = load(fullfile(fileparts(mfilename('fullpath')), 'hinf_ganancias.mat'));
c.nombre = 'H_\infty';
c.iniciar = @(p, y0, r0) struct('xi', 0, 'H', H, 'aw', antiwindup);
c.paso = @paso;
end

function [u, uL, s, ex] = paso(s, y, w, r, p)
    H = s.H;
    e = y - r;
    K = interp1(H.th, [H.Ki H.Kth H.Kw], min(max(r, H.th(1)), H.th(end)));
    u0 = interp1(H.r_u0, H.u0, r);
    uL = u0 - K(1)*s.xi - K(2)*e - K(3)*w;
    u = min(max(uL, 0), p.u_max);
    if ~s.aw || ~((uL >= p.u_max && e < 0) || (uL <= 0 && e > 0))
        s.xi = s.xi + p.Ts*e;
    end
    ex = [u0, -K(1)*s.xi, -K(2)*e, -K(3)*w];
end
