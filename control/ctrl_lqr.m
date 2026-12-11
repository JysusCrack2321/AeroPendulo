function c = ctrl_lqr()
% LQR del firmware control-lqr: realimentacion de [theta - r, omega] con K(r) y u0(r) programados (diseno_lqr.m)
L = load(fullfile(fileparts(mfilename('fullpath')), 'lqr_ganancias.mat'));
c.nombre = 'LQR';
c.iniciar = @(p, y0, r0) struct('L', L);
c.paso = @paso;
end

function [u, uL, s, ex] = paso(s, y, w, r, p)
    L = s.L;
    K = interp1(L.th, [L.Kth L.Kw], min(max(r, L.th(1)), L.th(end)));
    u0 = interp1(L.r_u0, L.u0, r);
    uL = u0 - K(1)*(y - r) - K(2)*w;
    u = min(max(uL, 0), p.u_max);
    ex = [u0, -K(1)*(y - r), -K(2)*w];
end
