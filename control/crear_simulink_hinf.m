% Construye aeropendulo_hinf.slx: H-infinito discreto con integrador y anti-windup,
% ganancias programadas por angulo + la misma planta no lineal de aeropendulo_lqr.slx
% (F(u) cuadratica, saturacion 0-255, PWM entero, ruido y ADC del encoder)
% y omega del giroscopio con ruido y sesgo.
%   u = u0(r) - Ki(r) xi - Kth(r) (y - r) - Kw(r) omega
% Ganancias: diseno_hinf.m -> hinf_ganancias.mat, leidas por parametros_hinf.m.
close all; clear;
aqui = fileparts(mfilename('fullpath'));
mdl = 'aeropendulo_hinf';
if bdIsLoaded(mdl), close_system(mdl, 0); end
archivo = fullfile(aqui, [mdl '.slx']);
if isfile(archivo), delete(archivo); end
new_system(mdl);
set_param(mdl, 'PreLoadFcn', 'p = parametros(); H = parametros_hinf();', 'StopTime', 'sum(p.sec_dur) - p.Ts', ...
    'Solver', 'ode45', 'MaxStep', '1e-3', 'SaveOutput', 'on');
p = parametros(); H = parametros_hinf(); assignin('base', 'p', p); assignin('base', 'H', H);

pos = @(x, y, w, h) [x, y, x + w, y + h];

%% referencia
add_block('simulink/Sources/Repeating Sequence Stair', [mdl '/Referencia'], ...
    'OutValues', 'p.sec_ref', 'tsamp', 'p.sec_dur(1)', 'Position', pos(30, 100, 60, 40));

%% controlador H-infinito (con integrador discreto y anti-windup condicional)
c = [mdl '/Hinf'];
add_block('simulink/Ports & Subsystems/Subsystem', c, 'Position', pos(170, 80, 140, 110));
delete_line(c, 'In1/1', 'Out1/1'); delete_block([c '/In1']); delete_block([c '/Out1']);
add_block('simulink/Sources/In1', [c '/r'], 'Position', pos(20, 40, 30, 14));
add_block('simulink/Sources/In1', [c '/theta medido'], 'Port', '2', 'Position', pos(20, 160, 30, 14));
add_block('simulink/Sources/In1', [c '/omega medido'], 'Port', '3', 'Position', pos(20, 280, 30, 14));

lut = @(nombre, datos, y) add_block('simulink/Lookup Tables/1-D Lookup Table', [c '/' nombre], ...
    'BreakpointsForDimension1', 'H.th', 'Table', datos, 'ExtrapMethod', 'Clip', 'Position', pos(140, y, 70, 40));
add_block('simulink/Lookup Tables/1-D Lookup Table', [c '/u0(r)'], 'BreakpointsForDimension1', 'H.r_u0', ...
    'Table', 'H.u0', 'ExtrapMethod', 'Clip', 'Position', pos(140, 0, 70, 40));
lut('Ki(r)', 'H.Ki', 60);
lut('Kth(r)', 'H.Kth', 130);
lut('Kw(r)', 'H.Kw', 250);

add_block('simulink/Math Operations/Sum', [c '/e = y - r'], 'Inputs', '-+', 'Position', pos(140, 190, 30, 40));
add_block('simulink/Discrete/Unit Delay', [c '/xi'], 'InitialCondition', '0', 'SampleTime', 'p.Ts', ...
    'Position', pos(260, 100, 35, 35));
add_block('simulink/Math Operations/Product', [c '/Ki xi'], 'Position', pos(340, 65, 40, 40));
add_block('simulink/Math Operations/Product', [c '/Kth e'], 'Position', pos(340, 160, 40, 40));
add_block('simulink/Math Operations/Product', [c '/Kw omega'], 'Position', pos(340, 260, 40, 40));
add_block('simulink/Math Operations/Sum', [c '/uL = u0 - K x'], 'Inputs', '+---', 'IconShape', 'rectangular', ...
    'Position', pos(430, 20, 30, 270));
add_block('simulink/Discontinuities/Saturation', [c '/Saturacion 0-255'], 'UpperLimit', 'p.u_max', 'LowerLimit', '0', ...
    'Position', pos(510, 135, 50, 40));
add_block('simulink/Sinks/Out1', [c '/u'], 'Position', pos(610, 148, 30, 14));

% Anti-windup: integra Ts*e solo cuando ~( (uL >= u_max && e < 0) || (uL <= 0 && e > 0) )
add_block('simulink/Sources/Constant', [c '/umax'], 'Value', 'p.u_max', 'Position', pos(210, 340, 45, 25));
add_block('simulink/Sources/Constant', [c '/cero'], 'Value', '0', 'Position', pos(210, 390, 45, 25));
add_block('simulink/Logic and Bit Operations/Relational Operator', [c '/uL >= umax'], 'Operator', '>=', 'Position', pos(290, 330, 35, 35));
add_block('simulink/Logic and Bit Operations/Relational Operator', [c '/e < 0'], 'Operator', '<', 'Position', pos(290, 375, 35, 35));
add_block('simulink/Logic and Bit Operations/Relational Operator', [c '/uL <= 0'], 'Operator', '<=', 'Position', pos(290, 420, 35, 35));
add_block('simulink/Logic and Bit Operations/Relational Operator', [c '/e > 0'], 'Operator', '>', 'Position', pos(290, 465, 35, 35));
add_block('simulink/Logic and Bit Operations/Logical Operator', [c '/sat sup'], 'Operator', 'AND', 'Position', pos(355, 345, 35, 35));
add_block('simulink/Logic and Bit Operations/Logical Operator', [c '/sat inf'], 'Operator', 'AND', 'Position', pos(355, 435, 35, 35));
add_block('simulink/Logic and Bit Operations/Logical Operator', [c '/windup'], 'Operator', 'NOR', 'Position', pos(420, 390, 35, 35));
add_block('simulink/Math Operations/Gain', [c '/Ts'], 'Gain', 'p.Ts', 'Position', pos(220, 210, 40, 30));
add_block('simulink/Math Operations/Product', [c '/Ts e habilitado'], 'Position', pos(480, 215, 35, 35));
add_block('simulink/Math Operations/Sum', [c '/xi_sig'], 'Inputs', '++', 'Position', pos(540, 200, 30, 35));

add_line(c, 'r/1', 'u0(r)/1', 'autorouting', 'on');
add_line(c, 'r/1', 'Ki(r)/1', 'autorouting', 'on');
add_line(c, 'r/1', 'Kth(r)/1', 'autorouting', 'on');
add_line(c, 'r/1', 'Kw(r)/1', 'autorouting', 'on');
add_line(c, 'r/1', 'e = y - r/1', 'autorouting', 'on');
add_line(c, 'theta medido/1', 'e = y - r/2', 'autorouting', 'on');
add_line(c, 'Ki(r)/1', 'Ki xi/1', 'autorouting', 'on');
add_line(c, 'xi/1', 'Ki xi/2', 'autorouting', 'on');
add_line(c, 'Kth(r)/1', 'Kth e/1', 'autorouting', 'on');
add_line(c, 'e = y - r/1', 'Kth e/2', 'autorouting', 'on');
add_line(c, 'Kw(r)/1', 'Kw omega/1', 'autorouting', 'on');
add_line(c, 'omega medido/1', 'Kw omega/2', 'autorouting', 'on');
add_line(c, 'u0(r)/1', 'uL = u0 - K x/1', 'autorouting', 'on');
add_line(c, 'Ki xi/1', 'uL = u0 - K x/2', 'autorouting', 'on');
add_line(c, 'Kth e/1', 'uL = u0 - K x/3', 'autorouting', 'on');
add_line(c, 'Kw omega/1', 'uL = u0 - K x/4', 'autorouting', 'on');
add_line(c, 'uL = u0 - K x/1', 'Saturacion 0-255/1', 'autorouting', 'on');
add_line(c, 'Saturacion 0-255/1', 'u/1', 'autorouting', 'on');

add_line(c, 'uL = u0 - K x/1', 'uL >= umax/1', 'autorouting', 'on');
add_line(c, 'umax/1', 'uL >= umax/2', 'autorouting', 'on');
add_line(c, 'e = y - r/1', 'e < 0/1', 'autorouting', 'on');
add_line(c, 'cero/1', 'e < 0/2', 'autorouting', 'on');
add_line(c, 'uL = u0 - K x/1', 'uL <= 0/1', 'autorouting', 'on');
add_line(c, 'cero/1', 'uL <= 0/2', 'autorouting', 'on');
add_line(c, 'e = y - r/1', 'e > 0/1', 'autorouting', 'on');
add_line(c, 'cero/1', 'e > 0/2', 'autorouting', 'on');
add_line(c, 'uL >= umax/1', 'sat sup/1', 'autorouting', 'on');
add_line(c, 'e < 0/1', 'sat sup/2', 'autorouting', 'on');
add_line(c, 'uL <= 0/1', 'sat inf/1', 'autorouting', 'on');
add_line(c, 'e > 0/1', 'sat inf/2', 'autorouting', 'on');
add_line(c, 'sat sup/1', 'windup/1', 'autorouting', 'on');
add_line(c, 'sat inf/1', 'windup/2', 'autorouting', 'on');
add_line(c, 'e = y - r/1', 'Ts/1', 'autorouting', 'on');
add_line(c, 'Ts/1', 'Ts e habilitado/1', 'autorouting', 'on');
add_line(c, 'windup/1', 'Ts e habilitado/2', 'autorouting', 'on');
add_line(c, 'xi/1', 'xi_sig/1', 'autorouting', 'on');
add_line(c, 'Ts e habilitado/1', 'xi_sig/2', 'autorouting', 'on');
add_line(c, 'xi_sig/1', 'xi/1', 'autorouting', 'on');

%% planta no lineal (sin ruido, cuantizacion, muestreo ni redondeo PWM)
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

%% lazo cerrado directo (sin ruido ni muestreo externo)
add_line(mdl, 'Referencia/1', 'Hinf/1');
add_line(mdl, 'Hinf/1', 'Planta/1');
add_line(mdl, 'Planta/1', 'Hinf/2', 'autorouting', 'on');
add_line(mdl, 'Planta/2', 'Hinf/3', 'autorouting', 'on');

%% salidas
add_block('simulink/Sinks/To Workspace', [mdl '/r'], 'VariableName', 'r_sl', 'SaveFormat', 'Timeseries', 'Position', pos(170, 20, 60, 25));
add_block('simulink/Sinks/To Workspace', [mdl '/u'], 'VariableName', 'u_sl', 'SaveFormat', 'Timeseries', 'Position', pos(400, 20, 60, 25));
add_block('simulink/Sinks/To Workspace', [mdl '/y'], 'VariableName', 'y_sl', 'SaveFormat', 'Timeseries', 'Position', pos(900, 137, 60, 25));
add_block('simulink/Sinks/Scope', [mdl '/Angulo'], 'NumInputPorts', '2', 'Position', pos(900, 60, 40, 50));
add_line(mdl, 'Referencia/1', 'r/1', 'autorouting', 'on');
add_line(mdl, 'Hinf/1', 'u/1', 'autorouting', 'on');
add_line(mdl, 'Planta/1', 'y/1', 'autorouting', 'on');
add_line(mdl, 'Planta/1', 'Angulo/1', 'autorouting', 'on');
add_line(mdl, 'Referencia/1', 'Angulo/2', 'autorouting', 'on');

Simulink.BlockDiagram.arrangeSystem(c);
Simulink.BlockDiagram.arrangeSystem(pl);
Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl, archivo);

%% validacion: H-infinito en Simulink con la misma planta y secuencia
out = sim(mdl);
t = out.y_sl.Time; y = squeeze(out.y_sl.Data);
r = interp1(out.r_sl.Time, squeeze(out.r_sl.Data), t, 'previous', 'extrap');
u = interp1(out.u_sl.Time, squeeze(out.u_sl.Data), t, 'previous', 'extrap');
M = metricas_escalones(t, r, y, u);
disp('Simulink H-infinito, secuencia del firmware (Mp en %, ts en s, ess en grados):');
disp(table(M.desde, M.hasta, M.Mp_pct, M.ts_s, M.ess_grados, ...
    'VariableNames', {'desde', 'hasta', 'Mp_Hinf', 'ts_Hinf', 'ess_Hinf'}));
close_system(mdl, 0);
