%% COBOT 4 GDL - CONTROL CINEMATICO (CLIK) + SECUENCIA TOMAR Y ENTREGAR PIEZA
% Basado en lo explicado por el profesor en el pizarron:
%
%   Error de tarea:   eta = r_e - r_t           (r_e = CD(q_r) con la tabla DH, r_t = objetivo)
%   Cinematica:       eta_dot = J(q_r) * q_r_dot
%   Ley cinematica:   q_r_dot = J'(J J')^-1 * u
%     PI:              u = -Kp*eta - KI*integral(eta)        -> convergencia asintotica
%     Super-Twisting:  u = -k1*|eta|^(1/2).*sign(eta) - k2*integral(sign(eta))  -> tiempo finito
%   Discretizacion:   q_r^n = q_r^(n-1) + T*q_r_dot   -> posiciones que se mandan a los motores
%
% Por que control CINEMATICO: los motores Steadywin se comandan en POSICION y su driver
% ya resuelve par/corriente. La ley de par del pizarron (tau = M(...) + C + G) necesitaria
% masas e inercias de cada eslabon, que aun no existen.
%
% Tarea de 4 componentes: x = [x; y; z; phi]
%   x,y,z : posicion del TCP [m] en el marco de la BASE DEL COBOT (no del piso).
%   phi   : inclinacion de la pinza [rad] en el plano vertical del brazo:
%           0 = horizontal, -pi/2 = apuntando hacia ABAJO, +pi/2 = hacia arriba.
%   q1 gira todo el brazo; q2, q3 y q4 tienen ejes paralelos, asi que q4 fija phi.
%
% RECOMENDACION: usar 'PI' (con KI = 0) en el robot. Llega suave a error cero y su
% trayectoria es una LINEA RECTA hacia el objetivo. El Super-Twisting llega antes pero se
% queda oscilando (chattering): en motores reales eso es vibracion y desgaste.
% La comparacion PI vs ST (seccion 3) se deja para el reporte.
%
% No requiere toolboxes. Unidades: m, rad, s.
% *** Todo lo marcado PRELIMINAR / PROVISIONAL / CONFIRMAR / MEDIR se debe corregir. ***
%
% ===== VERSION CON DATOS REALES (noviembre 2026; actualizada con el gripper del CAD) =====
% Cambios respecto a la version original (el controlador, la secuencia y las graficas NO cambian):
%   - Tabla DH: se calculo del CAD exportado de SolidWorks (error contra el CAD < 1e-9 m).
%     Quedan 4 filas (una por motor); las filas fijas 3, 6 y 7 ya van incluidas en los
%     desfases theta_off y en d2. El TCP (antes d_tcp) ahora va dentro de a4.
%   - q = angulo de MOTOR medido desde el REPOSO (brazo apoyado en sus topes al encender):
%       theta_i = signo_dh(i)*q_i + theta_off(i)
%     Asi q = 0 es la postura en que arranca el robot y lo que sale de aqui va directo a los
%     motores (offset = vueltas leidas en el homing).
%   - Limites reales: q2 en [-180, 0] (no pasa del piso / max 180 hacia atras),
%     q3 en [-315, 0] (no choca con el plastico), q4 +-175, q1 +-90.
%   - El origen (marco base) esta en el centro de la base, 7.4 cm ARRIBA del piso:
%     el piso esta en z = -0.074 m. La pieza y la entrega se pusieron 5 cm sobre el piso
%     (con la pinza hacia abajo, los dedos sobresalen 1.7 cm bajo el TCP).
%   - Gripper (Gripper_New del CAD): el TCP es el centro de las yemas de los dedos, a 0.280 m
%     del eje de q4 (a4). Los dedos cierran de lado (paralelo a los ejes de q2-q4).
%   - Postura inicial q0: una postura "lista" (codo arriba, pinza hacia abajo). Desde el reposo
%     el brazo esta doblado sobre si mismo y el CLIK no puede salir de ahi en linea recta:
%     primero se lleva a la postura lista con un movimiento articular (lo hace el firmware).
%   - Este archivo NO revisa choques con el piso ni con el pedestal. Eso, el modo "pinza
%     paralela al piso" (q4 automatica) y el gemelo digital estan en Cobot_4GDL_CLIK_Gemelo.m.
%
% Como adaptarlo:
%   - Cambiar la geometria: seccion 1 (tabla DH; el largo de la pinza es a4).
%   - Cambiar donde esta la pieza y la entrega: seccion 4 (vendran de la camara).
%   - Agregar o quitar pasos: lista "pasos" de la seccion 4.
%   - Pasarlo al robot: copiar paso_controlador, tarea_cobot, fk_cobot, jacobiano_tarea,
%     dh_estandar y articular_a_vueltas_motor. Llamar paso_controlador cada par.T segundos.

clear; clc; close all;

%% 1. PARAMETROS DEL ROBOT
% Tabla DH estandar CORREGIDA (calculada del CAD). Una fila por motor:
%   fila  a [m]    alpha [rad]  d [m]     theta_off [deg]
%    1    0        -pi/2        0.17995   0         (q1: giro de la base)
%    2    0.41761   0          -0.07550   13.091    (q2: hombro; d = desfase lateral total)
%    3    0.38000   0           0        -165.361   (q3: codo)
%    4    0.28000   0           0         180       (q4: muneca; a = eje q4 -> centro de los dedos)
par.a         = [0 0.41761 0.38000 0.28000];        % [m]
par.alpha     = [-pi/2 0 0 0];                      % [rad]
par.d         = [0.17995 -0.07550 0 0];             % [m]
par.theta_off = deg2rad([0 13.091 -165.361 180]);   % [rad] desfase con q = 0 (reposo)
par.signo_dh  = [1 1 -1 1];                         % el motor 3 gira al reves que la DH
% TCP: centro de las yemas de los dedos, sobre el eje x del ultimo marco, a a4 de la muneca.
% a4 = 0.280 m medido en el CAD con el gripper (la punta de los dedos queda a 0.297 m).

% Limites articulares en coordenadas de motor [grados desde el reposo]
par.q_min = deg2rad([ -90; -180; -315; -175]);  % q1, q4: PROVISIONALES (cables y pinza)
par.q_max = deg2rad([  90;    0;    0;  175]);  % q2: no pasa del piso, q3: no pasa del tope
par.z_piso = -0.074;                            % altura del piso en el marco base [m]

% Motores Steadywin GIM8108-48 (48:1), protocolo CANSimple (tipo ODrive).
par.relacion = 48;
par.signo_motor = [1; 1; 1; 1];          % q ya esta en sentido de motor (q2, q3, q4 medidos;
                                         % *** CONFIRMAR q1: + = izquierda, - = derecha ***)
par.offset_motor_vueltas = zeros(4,1);   % vueltas de cada motor en el REPOSO (se leen al
                                         % encender, con el brazo apoyado en sus topes)
par.id_nodo = [1; 2; 3; 4];              % *** CONFIRMAR: ID CAN de cada motor (q1..q4) ***

% Pinza: servo HS-485HB, PWM de 50 Hz.
par.pinza_abierta_us = 1000;   % ancho de pulso [us] *** PRELIMINAR: medir con la pinza real ***
par.pinza_cerrada_us = 1900;   % ancho de pulso [us] *** PRELIMINAR ***
par.t_pinza = 0.8;             % tiempo de espera para abrir/cerrar [s] *** PRELIMINAR ***

%% 2. PARAMETROS DEL CONTROLADOR
par.T = 0.02;            % periodo de control [s] (50 Hz)
par.ctrl = 'PI';         % 'PI' (recomendado en el robot) | 'ST' (Super-Twisting)

% PI. Con q_r (CLIK) no hay perturbacion que compensar: KI = 0 por defecto.
% Usar KI > 0 solo si se cierra el lazo con el q MEDIDO de los encoders.
par.Kp = 3.0;            % [1/s]  mas alto = mas rapido (las saturaciones lo limitan)
par.KI = 0.0;            % [1/s^2]

% Super-Twisting. Regla tipica: k1 = 1.5*sqrt(L), k2 = 1.1*L (L = cota de perturbacion).
par.k1 = 0.9;
par.k2 = 0.6;

% Seguridad
par.lambda = 0.02;           % amortiguamiento cerca de singularidades: J'(JJ'+lambda^2 I)^-1
par.v_max  = 0.15;           % velocidad lineal maxima del TCP [m/s]
par.w_max  = 0.6;            % velocidad maxima de phi [rad/s]
par.qd_max = 0.5*ones(4,1);  % velocidad articular maxima [rad/s] *** PROVISIONAL ***
par.tau_motor = 0.08;        % SOLO simulacion: respuesta del lazo de posicion del driver [s]

% Llegada a cada objetivo
par.tol_pos = 1e-3;          % [m]
par.tol_phi = deg2rad(0.5);  % [rad]
par.t_estable = 0.10;        % debe mantenerse dentro de tolerancia este tiempo [s]
par.t_max_paso = 10;         % si no llega en este tiempo, la secuencia se DETIENE [s]

% Posturas del brazo (angulos de motor desde el reposo)
q_reposo = deg2rad([0; 0; 0; 0]);           % al encender: apoyado en los topes
q0 = deg2rad([0; -100; -280; -120]);        % postura LISTA: codo arriba, pinza hacia abajo
                                            % (aqui empieza el CLIK)

x_rep = tarea_cobot(q_reposo, par);
fprintf('Reposo:          x=%.3f y=%.3f z=%.3f m, phi=%.1f deg\n', x_rep(1:3), rad2deg(x_rep(4)));
x_ini = tarea_cobot(q0, par);
fprintf('Postura inicial: x=%.3f y=%.3f z=%.3f m, phi=%.1f deg\n', x_ini(1:3), rad2deg(x_ini(4)));
dq_prueba = 1e-4*[1; -1; 1; -1];
err_jac = norm(tarea_cobot(q0+dq_prueba, par) - x_ini - jacobiano_tarea(q0, par)*dq_prueba);
fprintf('Chequeo Jacobiano (debe ser ~0): %.2e\n', err_jac);

%% 3. COMPARACION PI vs SUPER-TWISTING (para el reporte)
comparar_controladores = true;
if comparar_controladores
    x_obj = [0.45; 0.10; par.z_piso + 0.15; deg2rad(-90)];   % objetivo de ejemplo (sobre la pieza)
    par_st = par; par_st.ctrl = 'ST';
    par_pi = par; par_pi.ctrl = 'PI';
    res_st = simular(par_st, q0, x_obj, 8);
    res_pi = simular(par_pi, q0, x_obj, 8);
    reportar('Super-Twisting', res_st, par);
    reportar('PI', res_pi, par);

    figure('Name','Comparacion: error de posicion','Color','w');
    semilogy(res_st.t, 1000*res_st.err_pos, 'LineWidth',1.5); hold on;
    semilogy(res_pi.t, 1000*res_pi.err_pos, '--', 'LineWidth',1.5);
    yline(1000*par.tol_pos, ':k', 'tolerancia');
    grid on; xlabel('t [s]'); ylabel('||r_e - r_t|| [mm]');
    legend('Super-Twisting','PI','Location','best'); title('Convergencia del error de posicion');

    figure('Name','Comparacion: velocidad articular','Color','w');
    subplot(2,1,1); plot(res_st.t, res_st.qd.', 'LineWidth',1.2); grid on;
    ylabel('dq_r/dt [rad/s]'); title('Super-Twisting: queda oscilando (chattering)');
    subplot(2,1,2); plot(res_pi.t, res_pi.qd.', 'LineWidth',1.2); grid on;
    xlabel('t [s]'); ylabel('dq_r/dt [rad/s]'); title('PI: llega suave a cero');
    legend('q_1','q_2','q_3','q_4','Location','best');
end

%% 4. SECUENCIA: TOMAR UNA PIEZA Y ENTREGARLA
% Posiciones en el marco de la BASE DEL COBOT [m].
% *** PRELIMINAR: en el robot vendran de la camara (pieza) y de la mesa (entrega). ***
% El piso esta en z = -0.074 m: pieza y entrega a 5 cm sobre el piso (TCP = centro de los dedos).
pieza   = [0.45;  0.10; par.z_piso + 0.05];
entrega = [0.35; -0.35; par.z_piso + 0.05];
h_aprox = 0.10;                 % altura de aproximacion sobre cada punto [m]
phi_abajo = deg2rad(-90);       % pinza apuntando hacia abajo

ABIERTA = 0; CERRADA = 1;
pasos = [ ...
    paso_pinza('Abrir pinza', ABIERTA);
    paso_mover('Sobre la pieza',      [pieza + [0;0;h_aprox];   phi_abajo]);
    paso_mover('Bajar a la pieza',    [pieza;                   phi_abajo]);
    paso_pinza('Cerrar pinza', CERRADA);
    paso_mover('Subir con la pieza',  [pieza + [0;0;h_aprox];   phi_abajo]);
    paso_mover('Sobre la entrega',    [entrega + [0;0;h_aprox]; phi_abajo]);
    paso_mover('Bajar a la entrega',  [entrega;                 phi_abajo]);
    paso_pinza('Abrir pinza', ABIERTA);
    paso_mover('Subir',               [entrega + [0;0;h_aprox]; phi_abajo]);
    paso_mover('Regresar a postura lista', x_ini)];
% (De la postura lista al reposo se regresa con un movimiento articular, no con el CLIK.)

sec = simular_secuencia(par, q0, pasos);

fprintf('\nSECUENCIA (%s):\n', par.ctrl);
fprintf('%-3s %-22s %8s %8s  %-30s\n', '#', 'Paso', 't_fin[s]', 'estado', 'q final [deg]');
for i = 1:numel(sec.resumen)
    r = sec.resumen(i);
    if r.ok, estado = 'OK'; else, estado = 'FALLO'; end
    fprintf('%-3d %-22s %8.2f %8s  [%7.2f %7.2f %7.2f %7.2f]\n', ...
        i, r.nombre, r.t_fin, estado, rad2deg(r.q_final));
end
if sec.completa
    fprintf('Secuencia completa en %.2f s.\n', sec.t(end));
else
    fprintf('*** SECUENCIA DETENIDA: un objetivo no se alcanzo (alcance, limites o ganancias). ***\n');
end

%% 5. GRAFICAS DE LA SECUENCIA
figure('Name','Secuencia en el tiempo','Color','w');
subplot(3,1,1);
semilogy(sec.t, 1000*max(sec.err_pos, 1e-6), 'LineWidth',1.3); hold on;
yline(1000*par.tol_pos, ':k');
for i = 1:numel(sec.resumen), xline(sec.resumen(i).t_fin, ':', 'Color',[0.6 0.6 0.6]); end
grid on; ylabel('error [mm]'); title(['Secuencia tomar/entregar - ' par.ctrl]);
subplot(3,1,2);
plot(sec.t, rad2deg(sec.q_r.'), 'LineWidth',1.3); grid on; ylabel('q_r [deg]');
legend('q_1','q_2','q_3','q_4','Location','eastoutside');
subplot(3,1,3);
stairs(sec.t, sec.pinza, 'LineWidth',1.5); grid on; ylim([-0.2 1.2]);
yticks([0 1]); yticklabels({'abierta','cerrada'}); xlabel('t [s]'); ylabel('pinza');

figure('Name','Secuencia en 3D','Color','w');
plot3(sec.x(1,:), sec.x(2,:), sec.x(3,:), 'LineWidth',2); hold on;
[~, p0] = fk_cobot(q0, par);
plot3(p0(1,:), p0(2,:), p0(3,:), '-o', 'Color',[0.6 0.6 0.6]);
plot3(pieza(1), pieza(2), pieza(3), 'gs', 'MarkerSize',12, 'LineWidth',2);
plot3(entrega(1), entrega(2), entrega(3), 'm^', 'MarkerSize',12, 'LineWidth',2);
for i = 1:numel(pasos)
    if strcmp(pasos(i).tipo, 'mover')
        text(pasos(i).x_obj(1), pasos(i).x_obj(2), pasos(i).x_obj(3)+0.02, sprintf('%d', i));
    end
end
grid on; axis equal; view(3);
xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
legend('Trayectoria TCP','Brazo en postura inicial','Pieza','Entrega','Location','best');
title('Trayectoria de la pinza (numeros = pasos)');

animar = true;   % poner false para no animar
if animar
    figure('Name','Animacion','Color','w');
    ax = axes; hold(ax,'on'); grid(ax,'on'); axis(ax,'equal'); view(ax,3);
    xlim(ax,[-0.6 0.8]); ylim(ax,[-0.7 0.7]); zlim(ax,[par.z_piso 1.0]);
    patch(ax, [-0.6 0.8 0.8 -0.6], [-0.7 -0.7 0.7 0.7], par.z_piso*ones(1,4), [0.85 0.85 0.85], ...
          'FaceAlpha',0.4, 'EdgeColor','none');   % piso
    xlabel(ax,'X [m]'); ylabel(ax,'Y [m]'); zlabel(ax,'Z [m]');
    plot3(ax, pieza(1), pieza(2), pieza(3), 'gs', 'MarkerSize',12, 'LineWidth',2);
    plot3(ax, entrega(1), entrega(2), entrega(3), 'm^', 'MarkerSize',12, 'LineWidth',2);
    [~, pk] = fk_cobot(sec.q_r(:,1), par);
    hbrazo = plot3(ax, pk(1,:), pk(2,:), pk(3,:), '-o', 'LineWidth',2, 'MarkerSize',5);
    htray = plot3(ax, nan, nan, nan, ':', 'LineWidth',1.2);
    htit = title(ax, '');
    for n = 1:5:size(sec.q_r,2)
        [~, pk] = fk_cobot(sec.q_r(:,n), par);
        set(hbrazo, 'XData',pk(1,:), 'YData',pk(2,:), 'ZData',pk(3,:));
        set(htray, 'XData',sec.x(1,1:n), 'YData',sec.x(2,1:n), 'ZData',sec.x(3,1:n));
        set(htit, 'String', sprintf('t = %.1f s | %s', sec.t(n), sec.resumen(sec.paso(n)).nombre));
        drawnow;
    end
end

%% 6. COMANDOS PARA EL ROBOT
% Posicion final de cada paso convertida a vueltas de motor (CAN, comando 0x0C).
fprintf('\nCOMANDOS POR PASO (vueltas de motor, comando 0x0C):\n');
for i = 1:numel(sec.resumen)
    v = articular_a_vueltas_motor(sec.resumen(i).q_final, par);
    fprintf('%-3d %-22s [%9.4f %9.4f %9.4f %9.4f]  pinza %4d us\n', i, sec.resumen(i).nombre, ...
        v, pulso_pinza(sec.resumen(i).pinza, par));
end
fprintf('IDs CAN de posicion: ');
for k = 1:4
    fprintf('q%d=0x%03X  ', k, bitor(bitshift(par.id_nodo(k),5), hex2dec('0C')));
end
fprintf('\n');

% Toda la trayectoria cada par.T (para reproducirla en la S32K312 o revisarla en Excel).
guardar_csv = true;
if guardar_csv
    vueltas = zeros(4, numel(sec.t));
    for n = 1:numel(sec.t)
        vueltas(:,n) = articular_a_vueltas_motor(sec.q_r(:,n), par);
    end
    pulsos = arrayfun(@(e) pulso_pinza(e, par), sec.pinza);
    tabla = array2table([sec.t(:), sec.q_r.', vueltas.', pulsos(:)], 'VariableNames', ...
        {'t_s','q1_rad','q2_rad','q3_rad','q4_rad', ...
         'motor1_vueltas','motor2_vueltas','motor3_vueltas','motor4_vueltas','pinza_us'});
    writetable(tabla, 'trayectoria_cobot.csv');
    fprintf('Trayectoria guardada en trayectoria_cobot.csv (%d filas, cada %.0f ms).\n', ...
        numel(sec.t), 1000*par.T);
end
fprintf('*** Pendiente: sentido de q1, limites de q1/q4 y pulsos del servo de la pinza.          ***\n');
fprintf('*** Los offsets (vueltas en el reposo) se leen al encender, despues del homing.          ***\n');

%% ======================= FUNCIONES LOCALES =======================

function p = paso_mover(nombre, x_obj)
    p.nombre = nombre; p.tipo = 'mover'; p.x_obj = x_obj(:); p.pinza = NaN;
end

function p = paso_pinza(nombre, estado)
    p.nombre = nombre; p.tipo = 'pinza'; p.x_obj = nan(4,1); p.pinza = estado;
end

function sec = simular_secuencia(par, q0, pasos)
% Ejecuta los pasos en orden. Un paso "mover" termina cuando el error se mantiene dentro
% de tolerancia par.t_estable segundos; si pasa par.t_max_paso, la secuencia se detiene.
    n_max_total = numel(pasos)*ceil(max(par.t_max_paso, par.t_pinza)/par.T) + 1;
    sec.t = zeros(1,n_max_total); sec.q_r = zeros(4,n_max_total); sec.x = zeros(4,n_max_total);
    sec.err_pos = nan(1,n_max_total); sec.err_phi = nan(1,n_max_total);
    sec.pinza = zeros(1,n_max_total); sec.paso = ones(1,n_max_total);
    q_r = q0(:); q_m = q0(:); pinza = 0; t = 0; k = 0;
    sec.completa = true;
    for i = 1:numel(pasos)
        p = pasos(i);
        ok = false;
        if strcmp(p.tipo, 'mover')
            est.integral = zeros(4,1); est.v = zeros(4,1);   % reiniciar integradores
            n_estable = 0;
            for n = 1:round(par.t_max_paso/par.T)
                [q_r, est, info] = paso_controlador(q_r, est, p.x_obj, par);
                q_m = q_m + (q_r - q_m)*par.T/par.tau_motor;
                t = t + par.T; k = k + 1;
                sec.t(k) = t; sec.q_r(:,k) = q_r; sec.x(:,k) = tarea_cobot(q_r, par);
                sec.err_pos(k) = norm(info.eta(1:3)); sec.err_phi(k) = abs(info.eta(4));
                sec.pinza(k) = pinza; sec.paso(k) = i;
                if sec.err_pos(k) <= par.tol_pos && sec.err_phi(k) <= par.tol_phi
                    n_estable = n_estable + 1;
                else
                    n_estable = 0;
                end
                if n_estable*par.T >= par.t_estable
                    ok = true; break;
                end
            end
        else
            pinza = p.pinza;   % aqui se mandaria el pulso al servo
            for n = 1:round(par.t_pinza/par.T)
                q_m = q_m + (q_r - q_m)*par.T/par.tau_motor;
                t = t + par.T; k = k + 1;
                sec.t(k) = t; sec.q_r(:,k) = q_r; sec.x(:,k) = tarea_cobot(q_r, par);
                sec.pinza(k) = pinza; sec.paso(k) = i;
            end
            ok = true;
        end
        sec.resumen(i).nombre = p.nombre; %#ok<AGROW>
        sec.resumen(i).t_fin = t;
        sec.resumen(i).ok = ok;
        sec.resumen(i).q_final = q_r;
        sec.resumen(i).pinza = pinza;
        if ~ok
            warning('Paso %d (%s) no llego en %.1f s. Secuencia detenida.', i, p.nombre, par.t_max_paso);
            sec.completa = false;
            break;
        end
    end
    sec.t = sec.t(1:k); sec.q_r = sec.q_r(:,1:k); sec.x = sec.x(:,1:k);
    sec.err_pos = sec.err_pos(1:k); sec.err_phi = sec.err_phi(1:k);
    sec.pinza = sec.pinza(1:k); sec.paso = sec.paso(1:k);
end

function res = simular(par, q0, x_obj, t_final)
% Un solo objetivo durante t_final segundos (usado en la comparacion PI vs ST).
    N = round(t_final/par.T);
    q_r = q0(:);  q_m = q0(:);
    est.integral = zeros(4,1); est.v = zeros(4,1);
    res.t = (1:N)*par.T;
    res.q_r = zeros(4,N); res.q_m = zeros(4,N); res.qd = zeros(4,N);
    res.err_pos = zeros(1,N); res.err_phi = zeros(1,N); res.sigma_min = zeros(1,N);
    for n = 1:N
        [q_r, est, info] = paso_controlador(q_r, est, x_obj, par);
        q_m = q_m + (q_r - q_m)*par.T/par.tau_motor;
        res.q_r(:,n) = q_r; res.q_m(:,n) = q_m; res.qd(:,n) = info.qd;
        res.err_pos(n) = norm(info.eta(1:3)); res.err_phi(n) = abs(info.eta(4));
        res.sigma_min(n) = info.sigma_min;
    end
end

function [q_r, est, info] = paso_controlador(q_r, est, x_obj, par)
% UN periodo de control. ESTA es la funcion que se lleva al robot (NUC o micro).
% Entradas: q_r (4x1) referencia actual [rad], est (integradores), x_obj = [x;y;z;phi].
% Salida:   q_r del siguiente periodo -> articular_a_vueltas_motor -> CAN (0x0C).
    x = tarea_cobot(q_r, par);              % r_e = CD(q_r)  (usa la tabla DH)
    eta = x - x_obj(:);                     % eta = r_e - r_t
    eta(4) = envolver_angulo(eta(4));

    switch par.ctrl
        case 'PI'
            u = -par.Kp*eta - par.KI*est.integral;
        case 'ST'
            u = -par.k1*sqrt(abs(eta)).*sign(eta) + est.v;
        otherwise
            error('par.ctrl debe ser ''PI'' o ''ST''');
    end

    % Saturacion en espacio de tarea (conserva la direccion -> trayectoria recta con PI)
    saturado = false;
    nv = norm(u(1:3));
    if nv > par.v_max
        u(1:3) = u(1:3)*par.v_max/nv;  saturado = true;
    end
    if abs(u(4)) > par.w_max
        u(4) = sign(u(4))*par.w_max;   saturado = true;
    end

    % q_r_dot = J'(JJ' + lambda^2 I)^-1 u   (con lambda = 0 es la formula del pizarron)
    J = jacobiano_tarea(q_r, par);
    qd = (J.' / (J*J.' + par.lambda^2*eye(4))) * u;

    % Saturacion articular conservando la direccion
    escala = max(abs(qd)./par.qd_max);
    if escala > 1
        qd = qd/escala;  saturado = true;
    end

    % Integradores con anti-windup (no integrar mientras se satura)
    if ~saturado
        est.integral = est.integral + eta*par.T;
        est.v = est.v - par.k2*sign(eta)*par.T;
    end

    % Euler y limites articulares
    q_r = q_r + par.T*qd;
    q_r = min(max(q_r, par.q_min), par.q_max);

    info.eta = eta; info.qd = qd; info.saturado = saturado;
    info.sigma_min = min(svd(J));
end

function [x, T] = tarea_cobot(q, par)
% x = [x; y; z; phi] del TCP.
% q2, q3 y q4 tienen ejes paralelos: la inclinacion de la pinza es la suma de sus angulos DH
% (0 = horizontal hacia el frente, -pi/2 = hacia abajo, +pi/2 = hacia arriba).
    T = fk_cobot(q, par);
    th = par.signo_dh(:).*q(:) + par.theta_off(:);
    phi = envolver_angulo(-(th(2) + th(3) + th(4)));
    x = [T(1:3,4); phi];                     % 4a columna: posicion de la punta
end

function [T, puntos] = fk_cobot(q, par)
% Cinematica directa: producto de las 4 matrices DH (la ultima ya llega a la punta).
    th = par.signo_dh(:).*q(:) + par.theta_off(:);
    T = eye(4);
    puntos = zeros(3,5);                     % base, hombro, codo, muneca, punta
    for i = 1:4
        T = T*dh_estandar(par.a(i), par.alpha(i), par.d(i), th(i));
        puntos(:,i+1) = T(1:3,4);
    end
end

function J = jacobiano_tarea(q, par)
% Jacobiano 4x4 por diferencias centrales: se ajusta solo si cambia la DH o el TCP.
    h = 1e-6;
    J = zeros(4,4);
    for k = 1:4
        dq = zeros(4,1);  dq(k) = h;
        dx = tarea_cobot(q(:)+dq, par) - tarea_cobot(q(:)-dq, par);
        dx(4) = envolver_angulo(dx(4));
        J(:,k) = dx/(2*h);
    end
end

function T = dh_estandar(a, alpha, d, theta)
    ct = cos(theta); st = sin(theta);
    ca = cos(alpha); sa = sin(alpha);
    T = [ct, -st*ca,  st*sa, a*ct;
         st,  ct*ca, -ct*sa, a*st;
         0,   sa,     ca,    d;
         0,   0,      0,     1];
end

function a = envolver_angulo(a)
    a = atan2(sin(a), cos(a));
end

function vueltas = articular_a_vueltas_motor(q, par)
% Angulo de motor desde el reposo [rad] -> posicion del motor [vueltas] para el comando 0x0C.
    vueltas = par.offset_motor_vueltas + par.signo_motor.*q(:)*par.relacion/(2*pi);
end

function us = pulso_pinza(estado, par)
    if estado >= 0.5
        us = par.pinza_cerrada_us;
    else
        us = par.pinza_abierta_us;
    end
end

function reportar(nombre, res, par)
    ok = (res.err_pos <= par.tol_pos) & (res.err_phi <= par.tol_phi);
    ultimo_mal = find(~ok, 1, 'last');
    fprintf('\n%s:\n', nombre);
    if isempty(ultimo_mal)
        fprintf('  Dentro de tolerancia desde el inicio.\n');
    elseif ultimo_mal < numel(ok)
        fprintf('  Llega a tolerancia en t = %.2f s\n', res.t(ultimo_mal+1));
    else
        fprintf('  NO llego a tolerancia: objetivo fuera de alcance, limites o ganancias.\n');
    end
    fprintf('  Error final: %.3f mm, %.3f deg | sigma_min(J) minima = %.4f\n', ...
        1000*res.err_pos(end), rad2deg(res.err_phi(end)), min(res.sigma_min));
end
