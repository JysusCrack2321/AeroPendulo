function L = parametros_lqr()
% Ganancias del LQI y duty de equilibrio, en grados, para aeropendulo_lqr.slx.
%   u = u0(r) - Kth(r) (y - r) - Kw(r) omega - Kz(r) z,   z = suma Ts (y - r)
% Salen de diseno_lqr.m (lqr_ganancias.mat).
aqui = fileparts(mfilename('fullpath'));
archivo = fullfile(aqui, 'lqr_ganancias.mat');
if ~isfile(archivo)
    error('No existe lqr_ganancias.mat: corre primero diseno_lqr.m');
end
L = load(archivo);
L.sigma_giro = 3.0;    % std de omega_imu con el motor encendido [grados/s]
L.sesgo_giro = 0.3;    % sesgo residual tras la calibracion [grados/s]
end
