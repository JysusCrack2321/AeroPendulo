function H = parametros_hinf()
% Ganancias de H-infinito y duty de equilibrio, en grados, para aeropendulo_hinf.slx.
%   u = u0(r) - Ki(r) xi - Kth(r) (y - r) - Kw(r) omega
% Salen de diseno_hinf.m (hinf_ganancias.mat).
aqui = fileparts(mfilename('fullpath'));
archivo = fullfile(aqui, 'hinf_ganancias.mat');
if ~isfile(archivo)
    error('No existe hinf_ganancias.mat: corre primero diseno_hinf.m');
end
H = load(archivo);
H.sigma_giro = 3.0;    % std de omega_imu con el motor encendido [grados/s]
H.sesgo_giro = 0.3;    % sesgo residual tras la calibracion [grados/s]
end
