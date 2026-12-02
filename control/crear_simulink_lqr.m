% Construye aeropendulo_lqr.slx: LQI discreto con ganancias programadas por angulo + la misma planta
% no lineal de aeropendulo_pid.slx (F(u) cuadratica, saturacion 0-255, PWM entero, ruido y ADC del encoder)
% y omega del giroscopio con ruido y sesgo.
%   u = u0(r) - Kth(r) (y - r) - Kw(r) omega - Kz(r) z,   z = suma Ts (y - r)
% Ganancias: diseno_lqr.m -> lqr_ganancias.mat, leidas por parametros_lqr.m. Correr diseno_lqr.m antes.
close all; clear;
aqui = fileparts(mfilename('fullpath'));
mdl = 'aeropendulo_lqr';
if bdIsLoaded(mdl), close_system(mdl, 0); end
archivo = fullfile(aqui, [mdl '.slx']);
if isfile(archivo), delete(archivo); end
new_system(mdl);
set_param(mdl, 'PreLoadFcn', 'p = parametros(); L = parametros_lqr();', 'StopTime', 'sum(p.sec_dur) - p.Ts', ...
    'Solver', 'ode45', 'MaxStep', '1e-3', 'SaveOutput', 'on');
p = parametros(); L = parametros_lqr(); assignin('base', 'p', p); assignin('base', 'L', L);

pos = @(x, y, w, h) [x, y, x + w, y + h];

%% referencia
add_block('simulink/Sources/Repeating Sequence Stair', [mdl '/Referencia'], ...
    'OutValues', 'p.sec_ref', 'tsamp', 'p.sec_dur(1)', 'Position', pos(30, 100, 60, 40));

%% controlador LQI
c = [mdl '/LQI'];
add_block('simulink/Ports & Subsystems/Subsystem', c, 'Position', pos(170, 80, 140, 110));
delete_line(c, 'In1/1', 'Out1/1'); delete_block([c '/In1']); delete_block([c '/Out1']);
add_block('simulink/Sources/In1', [c '/r'], 'Position', pos(20, 40, 30, 14));
add_block('simulink/Sources/In1', [c '/theta medido'], 'Port', '2', 'Position', pos(20, 160, 30, 14));
add_block('simulink/Sources/In1', [c '/omega medido'], 'Port', '3', 'Position', pos(20, 260, 30, 14));
lut = @(nombre, datos, y) add_block('simulink/Lookup Tables/1-D Lookup Table', [c '/' nombre], ...
    'BreakpointsForDimension1', 'L.th', 'Table', datos, 'ExtrapMethod', 'Clip', 'Position', pos(140, y, 70, 40));
add_block('simulink/Lookup Tables/1-D Lookup Table', [c '/u0(r)'], 'BreakpointsForDimension1', 'L.r_u0', ...
    'Table', 'L.u0', 'ExtrapMethod', 'Clip', 'Position', pos(140, 0, 70, 40));
lut('Kth(r)', 'L.Kth', 80); lut('Kw(r)', 'L.Kw', 200); lut('Kz(r)', 'L.Kz', 320);
add_block('simulink/Math Operations/Sum', [c '/e = y - r'], 'Inputs', '-+', 'Position', pos(140, 150, 30, 40));
add_block('simulink/Discrete/Discrete-Time Integrator', [c '/z'], 'IntegratorMethod', 'Integration: Forward Euler', ...
    'gainval', '1', 'SampleTime', 'p.Ts', 'Position', pos(330, 400, 40, 40));
add_block('simulink/Math Operations/Product', [c '/Kth e'], 'Position', pos(260, 100, 40, 40));
add_block('simulink/Math Operations/Product', [c '/Kw omega'], 'Position', pos(260, 220, 40, 40));
add_block('simulink/Math Operations/Product', [c '/Kz z'], 'Position', pos(420, 330, 40, 40));
add_block('simulink/Math Operations/Sum', [c '/u0 - K x'], 'Inputs', '+---', 'IconShape', 'rectangular', ...
    'Position', pos(520, 20, 30, 340));
add_block('simulink/Discontinuities/Saturation', [c '/Saturacion 0-255'], 'UpperLimit', 'p.u_max', 'LowerLimit', '0', ...
    'Position', pos(590, 170, 50, 40));
add_block('simulink/Sinks/Out1', [c '/u'], 'Position', pos(690, 183, 30, 14));
% antiwindup por clamping: z solo integra si u no esta saturada (con un paso de retardo)
add_block('simulink/Math Operations/Sum', [c '/u_sat - u_libre'], 'Inputs', '+-', 'Position', pos(600, 260, 30, 40));
add_block('simulink/Logic and Bit Operations/Compare To Zero', [c '/sin saturar'], 'relop', '==', ...
    'Position', pos(660, 265, 50, 30));
add_block('simulink/Discrete/Unit Delay', [c '/retardo'], 'SampleTime', 'p.Ts', 'InitialCondition', '1', ...
    'Position', pos(660, 330, 40, 34), 'Orientation', 'left');
add_block('simulink/Math Operations/Product', [c '/e si no satura'], 'Position', pos(240, 400, 40, 40));
add_block('simulink/Signal Attributes/Data Type Conversion', [c '/a double'], 'OutDataTypeStr', 'double', ...
    'Position', pos(560, 330, 50, 34), 'Orientation', 'left');

add_line(c, 'r/1', 'u0(r)/1', 'autorouting', 'on');
add_line(c, 'r/1', 'Kth(r)/1', 'autorouting', 'on');
add_line(c, 'r/1', 'Kw(r)/1', 'autorouting', 'on');
add_line(c, 'r/1', 'Kz(r)/1', 'autorouting', 'on');
add_line(c, 'r/1', 'e = y - r/1', 'autorouting', 'on');
add_line(c, 'theta medido/1', 'e = y - r/2', 'autorouting', 'on');
add_line(c, 'Kth(r)/1', 'Kth e/1', 'autorouting', 'on');
add_line(c, 'e = y - r/1', 'Kth e/2', 'autorouting', 'on');
add_line(c, 'Kw(r)/1', 'Kw omega/1', 'autorouting', 'on');
add_line(c, 'omega medido/1', 'Kw omega/2', 'autorouting', 'on');
add_line(c, 'e = y - r/1', 'e si no satura/1', 'autorouting', 'on');
add_line(c, 'e si no satura/1', 'z/1', 'autorouting', 'on');
add_line(c, 'Kz(r)/1', 'Kz z/1', 'autorouting', 'on');
add_line(c, 'z/1', 'Kz z/2', 'autorouting', 'on');
add_line(c, 'u0(r)/1', 'u0 - K x/1', 'autorouting', 'on');
add_line(c, 'Kth e/1', 'u0 - K x/2', 'autorouting', 'on');
add_line(c, 'Kw omega/1', 'u0 - K x/3', 'autorouting', 'on');
add_line(c, 'Kz z/1', 'u0 - K x/4', 'autorouting', 'on');
add_line(c, 'u0 - K x/1', 'Saturacion 0-255/1', 'autorouting', 'on');
add_line(c, 'Saturacion 0-255/1', 'u/1', 'autorouting', 'on');
add_line(c, 'Saturacion 0-255/1', 'u_sat - u_libre/1', 'autorouting', 'on');
add_line(c, 'u0 - K x/1', 'u_sat - u_libre/2', 'autorouting', 'on');
add_line(c, 'u_sat - u_libre/1', 'sin saturar/1', 'autorouting', 'on');
add_line(c, 'sin saturar/1', 'retardo/1', 'autorouting', 'on');
add_line(c, 'retardo/1', 'a double/1', 'autorouting', 'on');
add_line(c, 'a double/1', 'e si no satura/2', 'autorouting', 'on');

%% PWM entero y planta no lineal (igual que aeropendulo_pid.slx, con omega de salida)
add_block('simulink/Math Operations/Rounding Function', [mdl '/PWM entero'], ...
    'Operator', 'round', 'Position', pos(350, 115, 50, 40));
pl = [mdl '/Planta'];
add_block('simulink/Ports & Subsystems/Subsystem', pl, 'Position', pos(440, 110, 130, 60));
delete_line(pl, 'In1/1', 'Out1/1'); delete_block([pl '/In1']); delete_block([pl '/Out1']);
add_block('simulink/Sources/In1', [pl '/u'], 'Position', pos(20, 60, 30, 14));
add_block('simulink/Math Operations/Polynomial', [pl '/Empuje F(u)'], 'coefs', 'p.Fcuad', 'Position', pos(80, 50, 70, 34));
add_block('simulink/Discontinuities/Saturation', [pl '/F >= 0'], 'UpperLimit', 'inf', 'LowerLimit', '0', 'Position', pos(175, 50, 40, 34));
add_block('simulink/Math Operations/Gain', [pl '/R'], 'Gain', 'p.R', 'Position', pos(250, 40, 40, 34));
add_block('simulink/Math Operations/Sum', [pl '/Suma de pares'], 'Inputs', '+--', 'IconShape', 'rectangular', ...
    'Position', pos(330, 35, 30, 90));
add_block('simulink/Math Operations/Gain', [pl '/Inversa de I'], 'Gain', '1/p.I', 'Position', pos(390, 50, 40, 34));
add_block('simulink/Continuous/Integrator', [pl '/omega'], 'Position', pos(460, 50, 34, 34));
add_block('simulink/Continuous/Integrator', [pl '/theta'], 'Position', pos(540, 50, 34, 34));
add_block('simulink/Math Operations/Trigonometric Function', [pl '/sin'], 'Operator', 'sin', ...
    'Position', pos(470, 130, 40, 30), 'Orientation', 'left');
add_block('simulink/Math Operations/Gain', [pl '/mgd'], 'Gain', 'p.mgd', 'Position', pos(390, 130, 50, 30), 'Orientation', 'left');
add_block('simulink/Math Operations/Gain', [pl '/b'], 'Gain', 'p.b', 'Position', pos(400, 180, 60, 30), 'Orientation', 'left');
add_block('simulink/Math Operations/Gain', [pl '/a grados'], 'Gain', '180/pi', 'Position', pos(620, 50, 50, 34));
add_block('simulink/Math Operations/Gain', [pl '/a grados por s'], 'Gain', '180/pi', 'Position', pos(620, 230, 50, 34));
add_block('simulink/Sinks/Out1', [pl '/theta [grados]'], 'Position', pos(710, 60, 30, 14));
add_block('simulink/Sinks/Out1', [pl '/omega [grados por s]'], 'Port', '2', 'Position', pos(710, 240, 30, 14));
add_line(pl, 'u/1', 'Empuje F(u)/1');
add_line(pl, 'Empuje F(u)/1', 'F >= 0/1');
add_line(pl, 'F >= 0/1', 'R/1');
add_line(pl, 'R/1', 'Suma de pares/1');
add_line(pl, 'Suma de pares/1', 'Inversa de I/1');
add_line(pl, 'Inversa de I/1', 'omega/1');
add_line(pl, 'omega/1', 'theta/1');
add_line(pl, 'theta/1', 'a grados/1');
add_line(pl, 'a grados/1', 'theta [grados]/1');
add_line(pl, 'theta/1', 'sin/1', 'autorouting', 'on');
add_line(pl, 'sin/1', 'mgd/1');
add_line(pl, 'mgd/1', 'Suma de pares/2', 'autorouting', 'on');
add_line(pl, 'omega/1', 'b/1', 'autorouting', 'on');
add_line(pl, 'b/1', 'Suma de pares/3', 'autorouting', 'on');
add_line(pl, 'omega/1', 'a grados por s/1', 'autorouting', 'on');
add_line(pl, 'a grados por s/1', 'omega [grados por s]/1', 'autorouting', 'on');

%% sensores: encoder (ruido + ADC) y giroscopio (ruido + sesgo), muestreados a Ts
add_block('simulink/Sources/Random Number', [mdl '/Ruido encoder'], 'Variance', 'p.sigma_theta^2', ...
    'SampleTime', 'p.Ts', 'Seed', '1', 'Position', pos(600, 40, 50, 30));
add_block('simulink/Math Operations/Sum', [mdl '/Encoder'], 'Inputs', '++', 'IconShape', 'rectangular', ...
    'Position', pos(680, 80, 30, 60));
add_block('simulink/Discontinuities/Quantizer', [mdl '/ADC'], 'QuantizationInterval', 'p.q_theta', ...
    'Position', pos(740, 93, 50, 34));
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Muestreo theta'], 'SampleTime', 'p.Ts', ...
    'Position', pos(820, 93, 40, 34));
add_block('simulink/Sources/Random Number', [mdl '/Ruido giroscopio'], 'Variance', 'L.sigma_giro^2', ...
    'SampleTime', 'p.Ts', 'Seed', '2', 'Position', pos(600, 230, 50, 30));
add_block('simulink/Sources/Constant', [mdl '/Sesgo giroscopio'], 'Value', 'L.sesgo_giro', ...
    'Position', pos(600, 280, 50, 30));
add_block('simulink/Math Operations/Sum', [mdl '/Giroscopio'], 'Inputs', '+++', 'IconShape', 'rectangular', ...
    'Position', pos(680, 170, 30, 80));
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Muestreo omega'], 'SampleTime', 'p.Ts', ...
    'Position', pos(740, 193, 40, 34));

add_line(mdl, 'Referencia/1', 'LQI/1');
add_line(mdl, 'LQI/1', 'PWM entero/1');
add_line(mdl, 'PWM entero/1', 'Planta/1');
add_line(mdl, 'Planta/1', 'Encoder/1', 'autorouting', 'on');
add_line(mdl, 'Ruido encoder/1', 'Encoder/2', 'autorouting', 'on');
add_line(mdl, 'Encoder/1', 'ADC/1');
add_line(mdl, 'ADC/1', 'Muestreo theta/1');
add_line(mdl, 'Muestreo theta/1', 'LQI/2', 'autorouting', 'on');
add_line(mdl, 'Planta/2', 'Giroscopio/1', 'autorouting', 'on');
add_line(mdl, 'Ruido giroscopio/1', 'Giroscopio/2', 'autorouting', 'on');
add_line(mdl, 'Sesgo giroscopio/1', 'Giroscopio/3', 'autorouting', 'on');
add_line(mdl, 'Giroscopio/1', 'Muestreo omega/1');
add_line(mdl, 'Muestreo omega/1', 'LQI/3', 'autorouting', 'on');

%% salidas
add_block('simulink/Sinks/To Workspace', [mdl '/r'], 'VariableName', 'r_sl', 'SaveFormat', 'Timeseries', 'Position', pos(170, 20, 60, 25));
add_block('simulink/Sinks/To Workspace', [mdl '/u'], 'VariableName', 'u_sl', 'SaveFormat', 'Timeseries', 'Position', pos(400, 20, 60, 25));
add_block('simulink/Sinks/To Workspace', [mdl '/y'], 'VariableName', 'y_sl', 'SaveFormat', 'Timeseries', 'Position', pos(900, 137, 60, 25));
add_block('simulink/Sinks/Scope', [mdl '/Angulo'], 'NumInputPorts', '2', 'Position', pos(900, 60, 40, 50));
add_line(mdl, 'Referencia/1', 'r/1', 'autorouting', 'on');
add_line(mdl, 'PWM entero/1', 'u/1', 'autorouting', 'on');
add_line(mdl, 'Muestreo theta/1', 'y/1', 'autorouting', 'on');
add_line(mdl, 'Muestreo theta/1', 'Angulo/1', 'autorouting', 'on');
add_line(mdl, 'Referencia/1', 'Angulo/2', 'autorouting', 'on');

Simulink.BlockDiagram.arrangeSystem(c);
Simulink.BlockDiagram.arrangeSystem(pl);
Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl, archivo);

%% validacion: LQI frente al PID, los dos en Simulink con la misma planta y la misma secuencia
out = sim(mdl);
t = out.y_sl.Time; y = squeeze(out.y_sl.Data);
r = interp1(out.r_sl.Time, squeeze(out.r_sl.Data), t, 'previous', 'extrap');
u = interp1(out.u_sl.Time, squeeze(out.u_sl.Data), t, 'previous', 'extrap');
M = metricas_escalones(t, r, y, u);
outP = sim('aeropendulo_pid');
tP = outP.y_sl.Time; yP = squeeze(outP.y_sl.Data);
uP = interp1(outP.u_sl.Time, squeeze(outP.u_sl.Data), tP, 'previous', 'extrap');
MP = metricas_escalones(tP, interp1(outP.r_sl.Time, squeeze(outP.r_sl.Data), tP, 'previous', 'extrap'), yP, uP);
close_system('aeropendulo_pid', 0);
T = table(M.desde, M.hasta, MP.Mp_pct, M.Mp_pct, MP.ts_s, M.ts_s, MP.ess_grados, M.ess_grados, ...
    'VariableNames', {'desde', 'hasta', 'Mp_PID', 'Mp_LQI', 'ts_PID', 'ts_LQI', 'ess_PID', 'ess_LQI'});
disp('Simulink, secuencia del firmware (Mp en %, ts en s, ess en grados):'); disp(T);
writetable(T, fullfile(aqui, 'metricas_simulink_lqr_vs_pid.csv'));

f = figure('Position', [100 100 1100 750]);
subplot(3,1,1); plot(tP, yP, 'Color', [0.55 0.55 0.55]); hold on; plot(t, y, 'Color', [0.85 0.15 0.15]);
stairs(t, r, 'k--'); grid on; ylabel('\theta [grados]');
legend('PID', 'LQI programado', 'referencia', 'Location', 'southeast');
title('Validacion en Simulink: LQI frente al PID (planta no lineal, ruido, ADC, PWM entero)');
subplot(3,1,2); plot(tP, uP, 'Color', [0.55 0.55 0.55]); hold on; plot(t, u, 'Color', [0.85 0.15 0.15]);
grid on; ylabel('u [duty]'); ylim([-5 150]);
subplot(3,1,3); plot(t, r - y, 'Color', [0.85 0.15 0.15]); grid on; ylabel('e LQI [grados]'); xlabel('t [s]');
exportgraphics(f, fullfile(aqui, 'figuras', 'sim_06_simulink_lqr_vs_pid.png'), 'Resolution', 150);
print(['-s' mdl], '-dpng', '-r150', fullfile(aqui, 'figuras', 'simulink_lqr_modelo.png'));
print(['-s' mdl '/LQI'], '-dpng', '-r150', fullfile(aqui, 'figuras', 'simulink_lqr_controlador.png'));
close_system(mdl, 0);
