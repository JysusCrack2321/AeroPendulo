function S = sim_aeropendulo(p, ctrl, caso, r_fun, T, semilla)
% Lazo cerrado discreto (Ts) sobre la planta no lineal (RK4, 10 subpasos), con los sensores del banco.
%   ctrl: struct con ctrl.iniciar(p, theta0, r0) -> estado y ctrl.paso(st, theta, omega, r, p) -> [u, uLibre, st, extra]
%   caso: struct opcional con m_add [kg], r_add [m] (masa agregada en el brazo desde t_m [s]), Ka (factor de empuje),
%         fc (friccion seca [grados/s^2]), tau_m (retardo de primer orden del empuje [s], 0 = ideal),
%         d_u (perturbacion de entrada [duty]) entre t_d y t_d_fin [s]
%   r_fun: @(t) referencia [grados];  T: duracion [s]
if nargin < 6, semilla = 1; end
rng(semilla);
caso = completar(caso);
Ts = p.Ts;
N = round(T / Ts);
coef = @(m) deal(p.R/(p.I + m*caso.r_add^2)*180/pi, (p.mgd + m*p.g*caso.r_add)/(p.I + m*caso.r_add^2)*180/pi, ...
                 p.b/(p.I + m*caso.r_add^2), p.mgd + m*p.g*caso.r_add);
[cu, cg, a, mgd] = coef(caso.m_add * (caso.t_m <= 0));
x = [r_fun(0); 0];
Fm = NaN;
st = ctrl.iniciar(p, x(1), r_fun(0));
S.t = (0:N-1).' * Ts;
[S.r, S.y, S.w, S.u, S.ul] = deal(zeros(N, 1));
S.extra = [];
q = 360 / 4096;
for k = 1:N
    t = S.t(k);
    r = r_fun(t);
    if caso.t_m > 0 && abs(t - caso.t_m) < Ts/2
        [cu, cg, a, mgd] = coef(caso.m_add);
    end
    y = q * round(x(1) / q) + p.sig_enc * randn;
    w = x(2) + p.sig_giro * randn;
    [u, ul, st, ex] = ctrl.paso(st, y, w, r, p);
    ud = u + caso.d_u * (t >= caso.t_d && t < caso.t_d_fin);
    S.r(k) = r; S.y(k) = x(1); S.w(k) = x(2); S.u(k) = u; S.ul(k) = ul;
    if ~isempty(ex)
        if isempty(S.extra), S.extra = zeros(N, numel(ex)); end
        S.extra(k, :) = ex(:).';
    end
    F = caso.Ka * max(polyval(p.Fcuad, min(max(ud, 0), 255)), 0);
    if isnan(Fm), Fm = mgd*sind(x(1))/p.R; end
    if caso.tau_m > 0
        Fm = F + (Fm - F) * exp(-Ts/caso.tau_m);
    else
        Fm = F;
    end
    h = Ts / 10;
    f = @(z) [z(2); cu*Fm - cg*sind(z(1)) - a*z(2) - caso.fc*tanh(z(2)/2)];
    for j = 1:10
        k1 = f(x); k2 = f(x + h/2*k1); k3 = f(x + h/2*k2); k4 = f(x + h*k3);
        x = x + h/6 * (k1 + 2*k2 + 2*k3 + k4);
    end
end
S.e = S.r - S.y;
end

function c = completar(c)
    d = struct('m_add', 0, 'r_add', 0.065, 't_m', 0, 'Ka', 1, 'fc', 0, 'tau_m', 0, 'd_u', 0, 't_d', Inf, 't_d_fin', Inf);
    if isempty(c), c = d; return; end
    for f = fieldnames(d).'
        if ~isfield(c, f{1}), c.(f{1}) = d.(f{1}); end
    end
end
