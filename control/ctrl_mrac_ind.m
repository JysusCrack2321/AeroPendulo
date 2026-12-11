function c = ctrl_mrac_ind(M)
% MRAC indirecto con modelo de referencia = lazo cerrado del LQR (diseno_lqr.m), estado [theta - r, omega]:
%   planta:    w' = th1 F(u) - th2 sin(theta) - th3 w + th4,   th = th_nom .* rho (th4 = th2_nom rho4)
%   modelo:    xm' = Am(r) xm,   Am = A_nom(r) - B_nom(r) K_lqr(r)
%   estimador: w^' = lam (w - w^) + th^' phi,   rho^' = G (th_nom .* phi) (w - w^) - sigma (rho - rho0)
%              phi = [F(u aplicada), -sin(theta), -w, 1]; zona muerta, proyeccion y sin adaptar th1 con u saturada
%   control:   con la planta estimada A^(r), B^(r) se recalculan las ganancias para que A^ - B^ K^ = Am
%              (con rho = rho0 son las del LQR) y el punto de operacion u0^(r):
%              u = u0^(r) - Kth^ (theta - r) - Kw^ omega
if nargin < 1, M = mrac_ind_parametros(); end
aqui = fileparts(mfilename('fullpath'));
L = load(fullfile(aqui, 'lqr_ganancias.mat'));
c.nombre = 'MRAC ind.';
c.M = M;
c.iniciar = @(p, y0, r0) struct('thm', y0, 'wm', 0, 'what', 0, 'rho', M.rho0(:), 'phi', zeros(4, 1), 'M', M, ...
                                'uSat', false, 'nom', nominal(p), 'L', L);
c.paso = @paso;
end

function n = nominal(p)
    n = [p.R/p.I*180/pi; p.w2*180/pi; p.a; p.w2*180/pi];
end

function [u, uL, s, ex] = paso(s, y, w, r, p)
    M = s.M; L = s.L; Ts = p.Ts; c = p.Fcuad;
    e1 = w - s.what;
    if abs(e1) > M.zona
        G = M.Gamma(:);
        if s.uSat, G(1) = 0; end
        s.rho = s.rho + Ts * G .* (s.nom .* s.phi) * (e1 - sign(e1)*M.zona);
    end
    s.rho = s.rho - Ts * M.sigma * (s.rho - M.rho0(:));
    s.rho = min(max(s.rho, M.rho_min(:)), M.rho_max(:));
    rho = s.rho;

    rr = min(max(r, L.th(1)), L.th(end));
    K = interp1(L.th, [L.Kth L.Kw], rr);
    u0n = interp1(L.r_u0, L.u0, r);
    kn = (2*c(1)*u0n + c(2)) * s.nom(1);
    Am = [0 1; -p.w2*cosd(r) - kn*K(1), -p.a - kn*K(2)];

    u0 = inv_empuje(s.nom(2)*(rho(2)*sind(r) - rho(4)) / (s.nom(1)*rho(1)), p);
    b2 = rho(1) * (2*c(1)*u0 + c(2)) * s.nom(1);
    Kth = (-rho(2)*p.w2*cosd(r) - Am(2,1)) / b2;
    Kw = (-rho(3)*p.a - Am(2,2)) / b2;
    uL = u0 - Kth*(y - r) - Kw*w;
    u = min(max(uL, 0), p.u_max);
    s.uSat = uL >= p.u_max || uL <= 0;

    xm = [s.thm - r; s.wm];
    xm = xm + Ts * Am * xm;
    s.thm = xm(1) + r; s.wm = xm(2);

    s.phi = [max(polyval(c, u), 0); -sind(y); -w; 1];
    s.what = s.what + Ts*(M.lam*(w - s.what) + (s.nom .* rho).' * s.phi);
    ex = [s.thm, rho.', Kth, Kw];
end

function u = inv_empuje(F, p)
    c = p.Fcuad;
    udz = (-c(2) + sqrt(c(2)^2 - 4*c(1)*c(3))) / (2*c(1));
    if F <= 0
        u = udz + F / (2*c(1)*udz + c(2));
        return
    end
    disc = c(2)^2 - 4*c(1)*(c(3) - F);
    if disc < 0
        u = 1e3;
    else
        u = (-c(2) + sqrt(disc)) / (2*c(1));
    end
end
