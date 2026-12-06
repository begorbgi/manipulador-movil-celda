%% configurar_gemelo.m
% Gemelo digital del cobot a partir de Final_assembly (importado con smimport).
%
% 1) Imprime la masa de cada cuerpo exportado, pieza por pieza, para compararla
%    con lo medido en SolidWorks (sobre todo los motores 8108-48).
% 2) Crea Final_assembly_gemelo.slx (el original NO se modifica) donde cada
%    articulacion se mueve con un angulo de referencia y Simscape CALCULA el par
%    que necesita el motor, igual que los drivers SteadyWin en modo posicion.
% 3) Simula 5 s y reporta el par de cada motor.
%
% Ejecutar en la carpeta donde estan Final_assembly.slx y Final_assembly_DataFile.m.
% Probar distintas posturas: cambiar q0 / amp en el workspace y volver a simular:
%   amp = [0 0.5 0.5 0.5];  out = sim('Final_assembly_gemelo');

mdl   = 'Final_assembly';
nuevo = 'Final_assembly_gemelo';

% Articulaciones en orden q1..q4 (segun el diagrama exportado).
% OJO: en Revolute_Joint (q1) la base del robot quedo como "follower":
% el signo de q1 esta invertido respecto a la convencion DH.
J = struct('blk', {'Revolute_Joint','Revolute_Joint1','Revolute_Joint2','Revolute_Joint3'}, ...
           'nom', {'q1','q2','q3','q4'});

% Masas esperadas (CAD, con el motor a 0.7627 kg): eslabon 1 = 1.261, eslabon 2 = 1.521,
% eslabon 3 = 1.249, eslabon 4 + gripper = 0.246 kg (el gripper: 0.079 kg; el servo de 70 g
% no esta en el CAD, asi que Simscape no lo incluye).

%% 0. Cargar el modelo original (sin guardarlo)
if bdIsLoaded(nuevo), close_system(nuevo, 0); end
if bdIsLoaded(mdl),   close_system(mdl, 0);   end
load_system(mdl);                          % su PreLoadFcn corre el DataFile
if ~exist('smiData', 'var')
    run([mdl '_DataFile.m']);
end
corregir_masa_motores();                   % el GIM8108-48 pesa 0.7627 kg (ficha)

%% 1. Masas exportadas (cada subsistema rigido, incluyendo subensambles anidados como el gripper)
fprintf('\n=== MASAS QUE TOMO SIMSCAPE (kg) ===\n');
subs = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
for i = 1:numel(subs)
    blks = find_system(subs{i}, 'LookUnderMasks', 'all', 'BlockType', 'Reference');
    blks = blks(contains(get_param(blks, 'SourceBlock'), 'Solid'));
    if isempty(blks), continue; end
    total = 0;
    fprintf('%s\n', subs{i});
    for s_ = 1:numel(blks)
        m = evalin('base', get_param(blks{s_}, 'Mass'));
        total = total + m;
        fprintf('    %-48s %7.3f\n', get_param(blks{s_}, 'ExtGeomFileName'), m);
    end
    fprintf('    TOTAL = %.3f kg\n\n', total);
end

%% 2. Articulaciones: movimiento por entrada, par calculado y medido
q0 = zeros(1, 4);
for k = 1:4
    blk = [mdl '/' J(k).blk];
    q0(k) = evalin('base', get_param(blk, 'PositionTargetValue'));   % pose del CAD
    if strcmp(get_param(blk, 'PositionTargetValueUnits'), 'deg')
        q0(k) = q0(k)*pi/180;
    end
    set_param(blk, 'PositionTargetSpecify', 'off', ...
                   'TorqueActuationMode',   'ComputedTorque', ...
                   'MotionActuationMode',   'InputMotion', ...
                   'SenseTorqueForce',      'on');
end
assignin('base', 'q0', q0);              % angulos de la pose exportada [rad]
assignin('base', 'amp', zeros(1, 4));    % amplitud de prueba [rad] (0 = quieto)
assignin('base', 'w_prueba', 0.5);       % frecuencia de prueba [rad/s]

%% 3. Bloques de entrada (angulo) y salida (par)
pos = cell2mat(get_param(find_system(mdl, 'SearchDepth', 1, 'Type', 'Block'), 'Position'));
x0  = max(pos(:, 3)) + 150;
mux = [mdl '/Mux_par'];
add_block('simulink/Signal Routing/Mux', mux, 'Inputs', '4', 'Position', [x0 100 x0+5 260]);
add_block('simulink/Sinks/Scope', [mdl '/Par_motores'], 'Position', [x0+60 160 x0+100 200]);
add_block('simulink/Sinks/To Workspace', [mdl '/Log_par'], 'VariableName', 'tau_motores', ...
          'SaveFormat', 'Timeseries', 'Position', [x0+60 240 x0+140 270]);
add_line(mdl, 'Mux_par/1', 'Par_motores/1', 'autorouting', 'on');
add_line(mdl, 'Mux_par/1', 'Log_par/1',     'autorouting', 'on');
phM = get_param(mux, 'PortHandles');

for k = 1:4
    blk  = [mdl '/' J(k).blk];
    p    = get_param(blk, 'Position');
    ref  = [mdl '/Ref_'  J(k).nom];
    s2ps = [mdl '/S2PS_' J(k).nom];
    ps2s = [mdl '/PS2S_' J(k).nom];

    add_block('simulink/Sources/Sine Wave', ref, 'Amplitude', sprintf('amp(%d)', k), ...
              'Bias', sprintf('q0(%d)', k), 'Frequency', 'w_prueba', 'SampleTime', '0', ...
              'Position', [p(1)-180 p(4)+40 p(1)-150 p(4)+70]);
    add_block('nesl_utility/Simulink-PS Converter', s2ps, 'Position', [p(1)-110 p(4)+40 p(1)-80 p(4)+70]);
    add_block('nesl_utility/PS-Simulink Converter', ps2s, 'Position', [p(3)+60 p(4)+40 p(3)+90 p(4)+70]);
    fijar(s2ps, 'Unit', 'rad');
    fijar(s2ps, 'FilteringAndDerivatives', 'filter');   % calcula velocidad y aceleracion
    fijar(s2ps, 'SimscapeFilterOrder', '2');
    fijar(s2ps, 'InputFilterTimeConstant', '0.01');
    fijar(ps2s, 'Unit', 'N*m');

    % Puertos nuevos de la junta = los que aun no tienen linea (q a la izquierda, t a la derecha)
    ph   = get_param(blk, 'PortHandles');
    inQ  = ph.LConn(arrayfun(@(h) get_param(h, 'Line') == -1, ph.LConn));
    outT = ph.RConn(arrayfun(@(h) get_param(h, 'Line') == -1, ph.RConn));
    assert(numel(inQ) == 1 && numel(outT) == 1, 'Puertos inesperados en %s', blk);

    phR = get_param(ref,  'PortHandles');
    phA = get_param(s2ps, 'PortHandles');
    phB = get_param(ps2s, 'PortHandles');
    add_line(mdl, phR.Outport(1), phA.Inport(1), 'autorouting', 'on');
    add_line(mdl, phA.RConn(1),   inQ,           'autorouting', 'on');
    add_line(mdl, outT,           phB.LConn(1),  'autorouting', 'on');
    add_line(mdl, phB.Outport(1), phM.Inport(k), 'autorouting', 'on');
end

%% 4. Guardar como modelo nuevo y simular
if isfile([nuevo '.slx']), delete([nuevo '.slx']); end
save_system(mdl, nuevo);                 % el original queda intacto en disco
set_param(nuevo, 'StopTime', '5');
out = sim(nuevo, 'ReturnWorkspaceOutputs', 'on');

d = out.tau_motores.Data;
d = reshape(d, [], 4);
fprintf('=== PAR DE LOS MOTORES (pose exportada, amp = [%s]) ===\n', num2str(evalin('base', 'amp')));
for k = 1:4
    fprintf('%s: angulo = %7.1f deg | par final = %7.2f N*m | max |par| = %6.2f N*m\n', ...
            J(k).nom, q0(k)*180/pi, d(end, k), max(abs(d(:, k))));
end
fprintf('Comparar con el par CONTINUO (nominal) del GIM8108-48 en su hoja de datos.\n');
open_system(nuevo);

%% ---------------------------------------------------------------------------
function fijar(b, p, v)
    try
        set_param(b, p, v);
    catch e
        warning('No pude fijar %s en %s (%s). Ajustalo a mano en el bloque.', p, b, e.message);
    end
end

function corregir_masa_motores()
% El GIM8108-48 pesa 0.7627 kg (ficha y exportacion anterior). En la exportacion del 24-nov el
% motor salio con 0.248 kg (cambio su material en SolidWorks). Aqui se escala su masa y sus
% inercias en smiData antes de simular. (Mejor aun: corregir el material en SolidWorks.)
    s = evalin('base', 'smiData');
    for i = 1:numel(s.Solid)
        if contains(s.Solid(i).ID, '8108-48') && abs(s.Solid(i).mass - 0.7627) > 0.01
            k = 0.7627/s.Solid(i).mass;
            s.Solid(i).mass = 0.7627;  s.Solid(i).MoI = k*s.Solid(i).MoI;  s.Solid(i).PoI = k*s.Solid(i).PoI;
            fprintf('Motor 8108-48 (Solid %d): masa corregida a 0.7627 kg\n', i);
        end
    end
    assignin('base', 'smiData', s);
end
