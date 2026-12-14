function out = mrac_ind_simulink_paso(in)
% Paso discreto del MRAC indirecto para Simulink (Interpreted MATLAB Fcn).
% Entrada in (15x1): [r; y; w; thm; wm; what; rho(1:4); phi(1:4); uSat]
% Salida out (13x1): [u; thm_sig; wm_sig; what_sig; rho_sig(1:4); phi_sig(1:4); uSat_sig]
persistent p L M nom
if isempty(p)
    p = parametros();
    L = parametros_lqr();
    M = mrac_ind_parametros();
    nom = [p.R/p.I*180/pi; p.w2*180/pi; p.a; p.w2*180/pi];
end

r    = in(1);
y    = in(2);
w    = in(3);
thm  = in(4);
wm   = in(5);
what = in(6);
rho  = in(7:10);
phi  = in(11:14);
uSat = in(15) > 0.5;

Ts = p.Ts;
c  = p.Fcuad;

e1 = w - what;
if abs(e1) > M.zona
    G = M.Gamma(:);
    if uSat, G(1) = 0; end
    rho = rho + Ts * G .* (nom .* phi) * (e1 - sign(e1)*M.zona);
end
rho = rho - Ts * M.sigma * (rho - M.rho0(:));
rho = min(max(rho, M.rho_min(:)), M.rho_max(:));

rr  = min(max(r, L.th(1)), L.th(end));
K   = interp1(L.th, [L.Kth L.Kw], rr);
u0n = interp1(L.r_u0, L.u0, r);
kn  = (2*c(1)*u0n + c(2)) * nom(1);
Am  = [0 1; -p.w2*cosd(r) - kn*K(1), -p.a - kn*K(2)];

u0  = inv_empuje(nom(2)*(rho(2)*sind(r) - rho(4)) / (nom(1)*rho(1)), p);
b2  = rho(1) * (2*c(1)*min(u0, 255) + c(2)) * nom(1);
Kth = (-rho(2)*p.w2*cosd(r) - Am(2,1)) / b2;
Kw  = (-rho(3)*p.a - Am(2,2)) / b2;
uL  = u0 - Kth*(y - r) - Kw*w;
u   = min(max(uL, 0), p.u_max);
uSat_sig = double(uL >= p.u_max || uL <= 0);

xm  = [thm - r; wm];
xm  = xm + Ts * Am * xm;
thm_sig = xm(1) + r;
wm_sig  = xm(2);

phi_sig  = [empuje(u, p); -sind(y); -w; 1];
what_sig = what + Ts*(M.lam*(w - what) + (nom .* rho).' * phi_sig);

out = [u; thm_sig; wm_sig; what_sig; rho; phi_sig; uSat_sig];
end
