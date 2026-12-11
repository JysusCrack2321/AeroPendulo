function c = ctrl_pid(antiwindup)
% PID del firmware control-pid (derivada filtrada sobre la medicion, integral trapezoidal, beta = 0)
if nargin < 1, antiwindup = true; end
c.nombre = 'PID';
c.iniciar = @(p, y0, r0) struct('I', u_equilibrio(p, y0) + p.Kp*(1 - p.beta)*y0, 'D', 0, 'eAnt', r0 - y0, 'yAnt', y0, 'aw', antiwindup);
c.paso = @paso;
end

function [u, uL, s, ex] = paso(s, y, ~, r, p)
    Ts = p.Ts;
    e = r - y;
    s.D = (2*p.Tf - Ts)/(2*p.Tf + Ts) * s.D - 2*p.Kd/(2*p.Tf + Ts) * (y - s.yAnt);
    In = s.I + p.Ki*Ts*0.5*(e + s.eAnt);
    P = p.Kp*(p.beta*r - y);
    uL = P + In + s.D;
    if ~s.aw || ~((uL > p.u_max && e > 0) || (uL < 0 && e < 0))
        s.I = In;
    end
    u = min(max(P + s.I + s.D, 0), p.u_max);
    s.eAnt = e; s.yAnt = y;
    ex = [P, s.I, s.D];
end

function u = u_equilibrio(p, th)
    c = p.Fcuad; c(3) = c(3) - p.mgd*sind(th)/p.R;
    r = roots(c); r = r(imag(r) == 0 & r >= 0);
    u = min(r);
end
