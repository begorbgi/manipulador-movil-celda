%% prueba_inicio_virtual.m
% Prueba en el brazo VIRTUAL la secuencia de inicio calculada con el CAD:
%   1) Reposo: eslabon 2 apoyado en el piso, eslabon 3 en su tope (piezas grises).
%   2) q2 sube hasta dejar el tubo 2 HORIZONTAL           -> en el robot: multi 2 -29.8
%   3) q3 corrige hasta dejar el tubo 3 PARALELO al tubo 2 -> en el robot: multi 3 -2.1
% con el mismo perfil que el firmware ("perfil 5 10": 5 grados/s, 10 grados/s^2).
%
% Crea Final_assembly_inicio.slx (Final_assembly.slx NO se modifica), agrega un
% piso al nivel de la base, simula, abre el Mechanics Explorer y grafica el par
% que necesita cada motor.
%
% Ejecutar en la carpeta Exportacion_solid (Final_assembly.slx + DataFile + STEP).

clear; clc; close all;

%% 1. PARAMETROS (angulos en coordenadas del modelo de Simscape, en grados)
% Calculados con la geometria del CAD (XML + STEP de la exportacion):
q2_reposo   = 60.21;   % esquina del codo (Cople_M_C_4) tocando el piso
q2_horiz    = 90.00;   % tubo 2 horizontal
q3_reposo   = -2.06;   % pieza gris de la muneca contra la pieza gris del hombro
q3_paralelo =  0.00;   % tubo 3 paralelo al tubo 2 (plegado)
q1_fijo     = 118.49;  % q1 y q4 se quedan como en la exportacion
q4_fijo     = 74.73;

v_max = 5;    % [grados/s]   igual que "perfil 5 10" en el firmware
a_max = 10;   % [grados/s^2]
y_piso = -0.074;          % [m] cara inferior de la base en el marco del ensamble
prueba_estirado = false;  % true: al final estira el brazo (q3 -> 180) para ver el par maximo

% Relacion modelo -> motor real (lo que mandas con "multi"):
% motor 2 negativo = se separa del piso; motor 3 negativo = se eleva
motor2 = @(q) -(q - q2_reposo);
motor3 = @(q) -(q - q3_reposo);

%% 2. TRAYECTORIA
T2 = duracion(q2_horiz - q2_reposo, v_max, a_max);
T3 = duracion(q3_paralelo - q3_reposo, v_max, a_max);
t_q2 = 1;                 % 1 s quieto en reposo
t_q3 = t_q2 + T2 + 1;     % 1 s quieto con el tubo 2 horizontal
t_fin = t_q3 + T3 + 2;
q3_meta = q3_paralelo;
if prueba_estirado
    t_est = t_fin;
    T4 = duracion(180 - q3_paralelo, v_max, a_max);
    t_fin = t_est + T4 + 2;
end
t = (0:0.01:t_fin)';
q2 = trap(t, t_q2, q2_reposo, q2_horiz, v_max, a_max);
q3 = trap(t, t_q3, q3_reposo, q3_meta, v_max, a_max);
if prueba_estirado
    q3 = q3 + trap(t, t_est, 0, 180 - q3_paralelo, v_max, a_max);
end
Q = [q1_fijo*ones(size(t)), q2, q3, q4_fijo*ones(size(t))];
for k = 1:4
    assignin('base', sprintf('ref_q%d', k), [t, deg2rad(Q(:,k))]);
end

%% 3. MODELO: articulaciones movidas por entrada, par calculado y medido
mdl = 'Final_assembly';  nuevo = 'Final_assembly_inicio';
if bdIsLoaded(nuevo), close_system(nuevo, 0); end
if bdIsLoaded(mdl),   close_system(mdl, 0);   end
load_system(mdl);
if ~exist('smiData', 'var'), run([mdl '_DataFile.m']); end

juntas = {'Revolute_Joint','Revolute_Joint1','Revolute_Joint2','Revolute_Joint3'};  % q1..q4
pos = cell2mat(get_param(find_system(mdl, 'SearchDepth', 1, 'Type', 'Block'), 'Position'));
x0  = max(pos(:, 3)) + 150;
add_block('simulink/Signal Routing/Mux', [mdl '/Mux_par'], 'Inputs', '4', 'Position', [x0 100 x0+5 260]);
add_block('simulink/Sinks/To Workspace', [mdl '/Log_par'], 'VariableName', 'tau', ...
          'SaveFormat', 'Timeseries', 'Position', [x0+60 165 x0+140 195]);
add_line(mdl, 'Mux_par/1', 'Log_par/1', 'autorouting', 'on');
phM = get_param([mdl '/Mux_par'], 'PortHandles');

for k = 1:4
    blk = [mdl '/' juntas{k}];
    set_param(blk, 'PositionTargetSpecify', 'off', 'TorqueActuationMode', 'ComputedTorque', ...
                   'MotionActuationMode', 'InputMotion', 'SenseTorqueForce', 'on');
    p = get_param(blk, 'Position');
    src = sprintf('%s/Ref_q%d', mdl, k);  s2ps = sprintf('%s/S2PS_q%d', mdl, k);  ps2s = sprintf('%s/PS2S_q%d', mdl, k);
    add_block('simulink/Sources/From Workspace', src, 'VariableName', sprintf('ref_q%d', k), ...
              'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value', ...
              'Position', [p(1)-200 p(4)+40 p(1)-150 p(4)+70]);
    add_block('nesl_utility/Simulink-PS Converter', s2ps, 'Position', [p(1)-110 p(4)+40 p(1)-80 p(4)+70]);
    add_block('nesl_utility/PS-Simulink Converter', ps2s, 'Position', [p(3)+60 p(4)+40 p(3)+90 p(4)+70]);
    fijar(s2ps, 'Unit', 'rad');
    fijar(s2ps, 'FilteringAndDerivatives', 'filter');
    fijar(s2ps, 'SimscapeFilterOrder', '2');
    fijar(s2ps, 'InputFilterTimeConstant', '0.01');
    fijar(ps2s, 'Unit', 'N*m');

    ph   = get_param(blk, 'PortHandles');
    inQ  = ph.LConn(arrayfun(@(h) get_param(h, 'Line') == -1, ph.LConn));
    outT = ph.RConn(arrayfun(@(h) get_param(h, 'Line') == -1, ph.RConn));
    assert(numel(inQ) == 1 && numel(outT) == 1, 'Puertos inesperados en %s', blk);
    phS = get_param(src, 'PortHandles'); phA = get_param(s2ps, 'PortHandles'); phB = get_param(ps2s, 'PortHandles');
    add_line(mdl, phS.Outport(1), phA.Inport(1), 'autorouting', 'on');
    add_line(mdl, phA.RConn(1), inQ, 'autorouting', 'on');
    add_line(mdl, outT, phB.LConn(1), 'autorouting', 'on');
    add_line(mdl, phB.Outport(1), phM.Inport(k), 'autorouting', 'on');
end

%% 4. PISO (solo visual) al nivel de la cara inferior de la base
try
    add_block(sprintf('sm_lib/Frames and\nTransforms/Rigid\nTransform'), [mdl '/T_piso'], 'Position', [40 520 80 560]);
    set_param([mdl '/T_piso'], 'TranslationMethod', 'Cartesian', ...
              'TranslationCartesianOffset', sprintf('[0 %g 0]', y_piso - 0.005), ...
              'TranslationCartesianOffsetUnits', 'm');
    add_block('sm_lib/Body Elements/Brick Solid', [mdl '/Piso'], 'Position', [120 520 160 560]);
    fijar([mdl '/Piso'], 'BrickDimensions', '[1.6 0.01 1.6]');
    fijar([mdl '/Piso'], 'BrickDimensionsUnits', 'm');
    fijar([mdl '/Piso'], 'GraphicDiffuseColor', '[0.55 0.6 0.65]');
    phW = get_param([mdl '/World_Frame'], 'PortHandles');
    phT = get_param([mdl '/T_piso'], 'PortHandles');
    phP = get_param([mdl '/Piso'], 'PortHandles');
    add_line(mdl, phW.RConn(1), phT.LConn(1), 'autorouting', 'on');
    add_line(mdl, phT.RConn(1), phP.RConn(1), 'autorouting', 'on');
catch e
    warning('No pude agregar el piso (%s). La simulacion sigue sin el.', e.message);
end

%% 5. GUARDAR, SIMULAR Y GRAFICAR
if isfile([nuevo '.slx']), delete([nuevo '.slx']); end
save_system(mdl, nuevo);
set_param(nuevo, 'StopTime', num2str(t_fin));
out = sim(nuevo, 'ReturnWorkspaceOutputs', 'on');   % se abre el Mechanics Explorer

tt  = out.tau.Time;
par = reshape(out.tau.Data, [], 4);
figure('Name', 'Secuencia de inicio - brazo virtual', 'Color', 'w');
subplot(2,1,1);
plot(t, motor2(q2), t, motor3(q3), 'LineWidth', 1.5); grid on;
ylabel('comando al motor [grados]'); legend('motor 2', 'motor 3', 'Location', 'best');
title('Lo que mandarias con "multi" (0 = reposo)');
subplot(2,1,2);
plot(tt, par(:,2:3), 'LineWidth', 1.5); grid on;
xlabel('t [s]'); ylabel('par [N\cdotm]'); legend('q2', 'q3', 'Location', 'best');
title('Par que necesita cada motor');

i_h = find(tt >= t_q3 - 0.5, 1);   % tubo 2 horizontal, antes de mover q3
fprintf('\n=== SECUENCIA DE INICIO (brazo virtual) ===\n');
fprintf('Comando q2: multi 2 %.1f   (reposo -> tubo 2 horizontal)\n', motor2(q2_horiz));
fprintf('Comando q3: multi 3 %.1f   (tope -> tubo 3 paralelo)\n',      motor3(q3_paralelo));
fprintf('Par en q2 con el tubo 2 horizontal y el eslabon 3 plegado: %.2f N*m (calculo del CAD: 6.29)\n', abs(par(i_h,2)));
fprintf('Par maximo durante la prueba: q2 = %.2f N*m, q3 = %.2f N*m\n', max(abs(par(:,2))), max(abs(par(:,3))));
if prueba_estirado
    fprintf('Par en q2 con el brazo estirado: %.2f N*m (calculo del CAD: 15.29)\n', abs(par(end,2)));
end

%% ---------------------------------------------------------------------------
function T = duracion(d, v, a)
    D = abs(d);
    if D > v^2/a, T = D/v + v/a; else, T = 2*sqrt(D/a); end
end

function q = trap(t, t0, qa, qb, v, a)
% Perfil trapezoidal de qa a qb que empieza en t0 (igual que el modo TRAP_TRAJ del driver).
    D = abs(qb - qa); s = sign(qb - qa);
    if D == 0, q = qa*ones(size(t)); return; end
    if D > v^2/a, ta = v/a; vp = v; else, ta = sqrt(D/a); vp = a*ta; end
    T = duracion(D, v, a);
    tau = t - t0; x = zeros(size(t));
    m1 = tau > 0 & tau <= ta;          x(m1) = 0.5*a*tau(m1).^2;
    m2 = tau > ta & tau <= T - ta;     x(m2) = 0.5*a*ta^2 + vp*(tau(m2) - ta);
    m3 = tau > T - ta & tau < T;       x(m3) = D - 0.5*a*(T - tau(m3)).^2;
    x(tau >= T) = D;
    q = qa + s*x;
end

function fijar(b, p, v)
    try
        set_param(b, p, v);
    catch e
        warning('No pude fijar %s en %s (%s). Ajustalo a mano en el bloque.', p, b, e.message);
    end
end
