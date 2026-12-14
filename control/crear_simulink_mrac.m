% Construye aeropendulo_mrac.slx: MRAC indirecto discreto sobre el LQR
% (ctrl_mrac_ind.m / mrac_ind_simulink_paso.m) + la misma planta no lineal de
% aeropendulo_lqr.slx (F(u) cuadratica, saturacion 0-255, PWM entero, ruido y ADC
% del encoder) y omega del giroscopio con ruido y sesgo.
% Ganancias base: lqr_ganancias.mat (parametros_lqr.m) y mrac_ind_parametros.m.
close all; clear;
aqui = fileparts(mfilename('fullpath'));
mdl = 'aeropendulo_mrac';
if bdIsLoaded(mdl), close_system(mdl, 0); end
archivo = fullfile(aqui, [mdl '.slx']);
if isfile(archivo), delete(archivo); end
new_system(mdl);
set_param(mdl, 'PreLoadFcn', 'clear mrac_ind_simulink_paso; p = parametros(); L = parametros_lqr(); M = mrac_ind_parametros();', ...
    'StopTime', 'sum(p.sec_dur) - p.Ts', 'Solver', 'ode45', 'MaxStep', '1e-3', 'SaveOutput', 'on');
clear mrac_ind_simulink_paso;
p = parametros(); L = parametros_lqr(); M = mrac_ind_parametros();
assignin('base', 'p', p); assignin('base', 'L', L); assignin('base', 'M', M);

pos = @(x, y, w, h) [x, y, x + w, y + h];

%% referencia
add_block('simulink/Sources/Repeating Sequence Stair', [mdl '/Referencia'], ...
    'OutValues', 'p.sec_ref', 'tsamp', 'p.sec_dur(1)', 'Position', pos(30, 100, 60, 40));

%% controlador MRAC indirecto
c = [mdl '/MRAC'];
add_block('simulink/Ports & Subsystems/Subsystem', c, 'Position', pos(170, 80, 140, 110));
delete_line(c, 'In1/1', 'Out1/1'); delete_block([c '/In1']); delete_block([c '/Out1']);
add_block('simulink/Sources/In1', [c '/r'], 'Position', pos(20, 40, 30, 14));
add_block('simulink/Sources/In1', [c '/theta medido'], 'Port', '2', 'Position', pos(20, 90, 30, 14));
add_block('simulink/Sources/In1', [c '/omega medido'], 'Port', '3', 'Position', pos(20, 140, 30, 14));

add_block('simulink/Signal Routing/Mux', [c '/Entradas'], 'Inputs', '4', 'Position', pos(110, 30, 10, 190));
add_block(['simulink/User-Defined Functions/Interpreted MATLAB' newline 'Function'], [c '/Paso MRAC'], ...
    'MATLABFcn', 'mrac_ind_simulink_paso', 'OutputDimensions', '13', 'SampleTime', 'p.Ts', ...
    'Position', pos(170, 105, 130, 40));
add_block('simulink/Signal Routing/Demux', [c '/Salidas'], 'Outputs', '[1 12]', 'Position', pos(350, 80, 10, 90));
add_block('simulink/Discrete/Unit Delay', [c '/Estado MRAC'], ...
    'InitialCondition', '[0; 0; 0; M.rho0(:); 0; 0; 0; 0; 0]', 'SampleTime', 'p.Ts', ...
    'Position', pos(220, 220, 45, 35));
add_block('simulink/Sinks/Out1', [c '/u'], 'Position', pos(430, 95, 30, 14));

add_line(c, 'r/1', 'Entradas/1', 'autorouting', 'on');
add_line(c, 'theta medido/1', 'Entradas/2', 'autorouting', 'on');
add_line(c, 'omega medido/1', 'Entradas/3', 'autorouting', 'on');
add_line(c, 'Estado MRAC/1', 'Entradas/4', 'autorouting', 'on');
add_line(c, 'Entradas/1', 'Paso MRAC/1', 'autorouting', 'on');
add_line(c, 'Paso MRAC/1', 'Salidas/1', 'autorouting', 'on');
add_line(c, 'Salidas/1', 'u/1', 'autorouting', 'on');
add_line(c, 'Salidas/2', 'Estado MRAC/1', 'autorouting', 'on');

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
add_line(mdl, 'Referencia/1', 'MRAC/1');
add_line(mdl, 'MRAC/1', 'Planta/1');
add_line(mdl, 'Planta/1', 'MRAC/2', 'autorouting', 'on');
add_line(mdl, 'Planta/2', 'MRAC/3', 'autorouting', 'on');

%% salidas
add_block('simulink/Sinks/To Workspace', [mdl '/r'], 'VariableName', 'r_sl', 'SaveFormat', 'Timeseries', 'Position', pos(170, 20, 60, 25));
add_block('simulink/Sinks/To Workspace', [mdl '/u'], 'VariableName', 'u_sl', 'SaveFormat', 'Timeseries', 'Position', pos(400, 20, 60, 25));
add_block('simulink/Sinks/To Workspace', [mdl '/y'], 'VariableName', 'y_sl', 'SaveFormat', 'Timeseries', 'Position', pos(900, 137, 60, 25));
add_block('simulink/Sinks/Scope', [mdl '/Angulo'], 'NumInputPorts', '2', 'Position', pos(900, 60, 40, 50));
add_line(mdl, 'Referencia/1', 'r/1', 'autorouting', 'on');
add_line(mdl, 'MRAC/1', 'u/1', 'autorouting', 'on');
add_line(mdl, 'Planta/1', 'y/1', 'autorouting', 'on');
add_line(mdl, 'Planta/1', 'Angulo/1', 'autorouting', 'on');
add_line(mdl, 'Referencia/1', 'Angulo/2', 'autorouting', 'on');

Simulink.BlockDiagram.arrangeSystem(c);
Simulink.BlockDiagram.arrangeSystem(pl);
Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl, archivo);

%% validacion: MRAC indirecto en Simulink con la misma planta y secuencia
out = sim(mdl);
t = out.y_sl.Time; y = squeeze(out.y_sl.Data);
r = interp1(out.r_sl.Time, squeeze(out.r_sl.Data), t, 'previous', 'extrap');
u = interp1(out.u_sl.Time, squeeze(out.u_sl.Data), t, 'previous', 'extrap');
M = metricas_escalones(t, r, y, u);
disp('Simulink MRAC indirecto, secuencia del firmware (Mp en %, ts en s, ess en grados):');
disp(table(M.desde, M.hasta, M.Mp_pct, M.ts_s, M.ess_grados, ...
    'VariableNames', {'desde', 'hasta', 'Mp_MRAC', 'ts_MRAC', 'ess_MRAC'}));
close_system(mdl, 0);
