%% COBOT 4 GDL - CLIK (PI) + MUNECA PARALELA AL PISO + LIMITES FISICOS + GEMELO DIGITAL
% MUNECA PARALELA (par.muneca_paralela = true):
%   El CLIK solo controla q1, q2 y q3 para llevar la punta (x, y, z) al objetivo.
%   q4 NO se controla: en cada periodo se CALCULA con q2 y q3 para que la pinza quede
%   siempre paralela al piso (como q2, q3 y q4 son paralelos, la inclinacion de la pinza
%   es la suma theta2 + theta3 + theta4, y basta despejar theta4).
%   Con la geometria actual (calculado con el CAD):
%     - el centro de los dedos (TCP) puede bajar hasta ~6 cm del piso
%     - las piezas deben estar a 46 cm o mas del eje de la base (48 cm si se acercan desde
%       17 cm de altura); mas cerca, el codo llega a su limite (q3 = -315) o choca con el pedestal
% Version que junta:
%   - Cinematica CORREGIDA con el CAD (la DH anterior tenia errores de hasta 60 mm).
%   - Angulos en COORDENADAS DE MOTOR: 0 = REPOSO (homing contra topes), en grados
%     de salida, con el signo real de cada motor. Es lo mismo que se manda con "multi".
%   - Limites por articulacion y una revision de CHOQUES (piso, base, hombro) que se
%     aplica en cada periodo: si el siguiente paso choca, el brazo NO se mueve y la
%     secuencia se detiene.
%   - Secuencia: inicio -> pose lista -> tomar pieza -> entregar -> regresar.
%   - Al final mueve el brazo VIRTUAL (Simscape) con la misma trayectoria y grafica el par.
%
% Control (igual que antes, explicado en el pizarron):
%   eta = r_e - r_t,   q_dot = J'(J J' + lambda^2 I)^-1 u,   u = -Kp*eta - KI*int(eta)
%   q^n = q^(n-1) + T*q_dot
% Tarea x = [x; y; z; phi] del TCP en el marco 0:
%   origen sobre el eje de q1 a la altura de la cara superior del pedestal (z del piso = -0.074 m),
%   z hacia arriba, x hacia el frente del brazo con q1 = 0.
%   phi = angulo de la pinza en el plano del brazo: 0 = horizontal al frente, -90 = hacia abajo.
%
% Convencion de los motores (medida en el robot real), desde el reposo:
%   q2 < 0 separa el eslabon 2 del piso    | q2 > 0 lo empuja contra el piso (PROHIBIDO)
%   q3 < 0 eleva el eslabon 3              | q3 > 0 lo empuja contra el hombro (PROHIBIDO)
%   q4 > 0 baja la pinza
%
% Unidades internas: m, rad, s. Lo marcado CONFIRMAR / PROVISIONAL se debe revisar.

clear; clc; close all;

%% 1. ROBOT
% --- DH estandar CORREGIDA (calculada del CAD exportado; error vs CAD < 1e-9 m) ---
%   theta_i = signo_dh(i)*q_i + theta_off(i)     (q_i = angulo de motor desde el reposo)
%   fila  a [m]    alpha [rad]  d [m]     theta_off
%    1    0        -pi/2        0.17995   0        (q1: giro de la base)
%    2    0.41761   0          -0.07550   13.091   (q2: hombro; d = desfase lateral total)
%    3    0.38000   0           0         -165.361 (q3: codo)
%    4    0.28000   0           0         180      (q4: muneca; a = eje q4 -> centro de los dedos)
par.a         = [0 0.41761 0.38000 0.28000];
par.alpha     = [-pi/2 0 0 0];
par.d         = [0.17995 -0.07550 0 0];
par.theta_off = deg2rad([0 13.091 -165.361 180]);   % q4 = 0 (reposo): pinza girada 180 deg
                                                     % respecto al eslabon 3 (antes era 0)
par.signo_dh  = [1 1 -1 1];
% a(4) = 0.280 m: del eje de q4 al CENTRO de las yemas de los dedos (TCP), medido en el CAD
% con el gripper (Gripper_New). La punta de los dedos queda a 0.297 m del eje de q4.
% (El centro de los dedos esta 2.7 mm fuera del eje del tubo: se desprecia.)

% --- Limites articulares en coordenadas de motor [grados desde el reposo] ---
par.q_min = deg2rad([ -90; -180; -315; -175]);  % q1, q4: PROVISIONALES (q4: depende de la pinza y cables)
par.q_max = deg2rad([  90;    0;    0;  175]);  % q2: no pasa del piso, q3: no pasa del tope

% --- Geometria para la revision de choques (capsulas en el plano del brazo) [m] ---
% Validada contra el CAD exacto: ningun choque real queda sin detectar.
g.z_piso  = -0.074;   g.z_base = 0.0195;  g.R_base = 0.121;   % pedestal
g.r_hombro = 0.0552;  g.r_hombro_abajo = 0.113;               % carcasa del hombro (q2)
g.z_cuerpo = 0.1247;  g.r_cuerpo = 0.0993;                    % cuerpo del eslabon 1
g.r_tubo3 = 0.0191;   g.r_codo3 = 0.0848;                     % tubo 3 y conector en q3
g.L_muneca = 0.06;    g.r_muneca = 0.0545;                    % carcasa de q4
g.L_tubo4 = 0.12;     g.r_tubo4 = 0.0484;                     % conector + tubo del eslabon 4
% Gripper (del CAD): capsula = segmento a lo largo de la pinza, desplazado de lado en el plano
% del brazo. [x_ini x_fin desfase radio]: x medido desde el eje de q4; desfase hacia "abajo de la
% pinza" (con la pinza paralela al piso, + = hacia el piso).
g.pinza_cuerpo = [0.0850 0.2152 -0.0212 0.0462];   % carcasa + servo + engranes (sobresale 67 mm
                                                   % hacia arriba y 25 mm hacia abajo del tubo)
g.pinza_dedos  = [0.2160 0.2966  0.0027 0.0163];   % los 4 dedos
g.margen = 0.005;
% Siluetas del CAD en celdas de 5 mm (en el plano del brazo) para que el eslabon 4 + gripper no
% choque con el eslabon 2 cuando el codo esta muy doblado (reposo, pose de trabajo).
%   sil_L2: [x y] en el marco DH 2 (origen en el eje de q3)
%   sil_L4: [x y] desde el eje de q4, x a lo largo de la pinza, y hacia "abajo de la pinza"
g.r_sil = 0.0035;      % radio de cada celda (celdas de 5 mm)
[g.sil_L2, g.sil_L4] = siluetas_cad();   % datos al final del archivo
par.g = g;

% --- Motores Steadywin GIM8108-48 ---
par.relacion = 48;
par.signo_real = [1; 1; 1; 1];   % *** CONFIRMAR q1 (q2, q3, q4 ya coinciden con lo medido) ***
par.id_nodo = [1; 2; 3; 4];      % *** CONFIRMAR ***
% Las vueltas de cada motor en el reposo se toman al encender (homing contra topes):
par.offset_motor_vueltas = zeros(4,1);

% --- Pinza (servo HS-485HB) ---
par.pinza_abierta_us = 1000;  par.pinza_cerrada_us = 1900;  par.t_pinza = 0.8;   % PRELIMINAR

%% 2. CONTROLADOR
par.muneca_paralela = true;   % true: q4 automatica (pinza paralela al piso) | false: CLIK de 4 ejes
par.phi_ref = 0;              % inclinacion fija de la pinza [rad]: 0 = horizontal hacia el frente
par.T = 0.02;   par.ctrl = 'PI';   par.Kp = 3.0;   par.KI = 0.0;   par.k1 = 0.9;   par.k2 = 0.6;
par.lambda = 0.02;   par.v_max = 0.15;   par.w_max = 0.6;   par.qd_max = 0.5*ones(4,1);
par.tol_pos = 1e-3;  par.tol_phi = deg2rad(0.5);  par.t_estable = 0.10;  par.t_max_paso = 12;
% Movimientos articulares (inicio, ir a la pose lista): igual que "perfil 5 10" del firmware
par.v_art = deg2rad(5);   par.a_art = deg2rad(10);

%% 3. POSES
q_reposo  = deg2rad([0;    0;    0;   0]);   % al encender (q4 = 0: muneca a 180 deg del eslabon 3)
q_trabajo = deg2rad([0; -29.8; -2.1;  0]);   % tubo 2 horizontal, tubo 3 paralelo (calculado del CAD)
if par.muneca_paralela
    q_lista = deg2rad([0; -82.5; -312.1; 0]);   % codo arriba, punta 45 cm al frente y 20 cm arriba
    q_lista(4) = q4_paralela(q_lista, par);    % muneca calculada: pinza paralela al piso
else
    q_lista = deg2rad([0; -100; -280; -120]);   % codo arriba, pinza hacia abajo al frente
end

for nom = {'q_reposo','q_trabajo','q_lista'}
    qq = eval(nom{1}); x = tarea_cobot(qq, par);
    fprintf('%-10s TCP = [%6.3f %6.3f %6.3f] m  phi = %6.1f deg  | choque: %s\n', nom{1}, x(1:3), ...
            rad2deg(x(4)), texto(zona_prohibida(qq, par)));
end
dq = 1e-4*[1;-1;1;-1];
fprintf('Chequeo Jacobiano (debe ser ~0): %.2e\n', ...
        norm(tarea_cobot(q_lista+dq,par) - tarea_cobot(q_lista,par) - jacobiano_tarea(q_lista,par)*dq));

%% 4. SECUENCIA
if par.muneca_paralela   % *** vendran de la camara *** (centro de los dedos 7 cm sobre el piso)
    pieza = [0.51; 0.10; g.z_piso + 0.07];   entrega = [0.25; -0.50; g.z_piso + 0.07];
else                     % pinza hacia abajo: los dedos sobresalen 1.7 cm bajo el TCP
    pieza = [0.45; 0.10; g.z_piso + 0.05];   entrega = [0.35; -0.35; g.z_piso + 0.05];
end
h = 0.10;   abajo = deg2rad(-90);   % abajo solo se usa con par.muneca_paralela = false
pasos = [ ...
    p_art('Inicio (reposo -> trabajo)', q_trabajo, deg2rad(15));  % los primeros 15 grados sin revision:
    p_art('Ir a pose lista', q_lista, 0);                          % arranca apoyado en sus topes
    p_pinza('Abrir pinza', 0);
    p_tarea('Sobre la pieza',     [pieza + [0;0;h]; abajo]);
    p_tarea('Bajar a la pieza',   [pieza; abajo]);
    p_pinza('Cerrar pinza', 1);
    p_tarea('Subir con la pieza', [pieza + [0;0;h]; abajo]);
    p_tarea('Sobre la entrega',   [entrega + [0;0;h]; abajo]);
    p_tarea('Bajar a la entrega', [entrega; abajo]);
    p_pinza('Abrir pinza', 0);
    p_tarea('Subir',              [entrega + [0;0;h]; abajo]);
    p_art('Regresar a lista', q_lista, 0, true);
    p_art('Regresar a trabajo', q_trabajo, 0)];
% El 4o argumento (true) mantiene la pinza paralela al piso TAMBIEN durante un movimiento de
% motores. "Ir a pose lista" y "Regresar a trabajo" NO lo llevan: ahi el eslabon 3 da casi una
% vuelta (q3 de -2 a -312 deg) y la muneca tendria que contragirar ~257 deg (limite: 175).
% En esos dos la pinza va VACIA y solo esta paralela al inicio y al final.
% Con pieza en la pinza (pasos de tarea) siempre va paralela.

sec = ejecutar(par, q_reposo, pasos);

fprintf('\n%-3s %-28s %8s %-10s %-38s %s\n', '#', 'Paso', 't_fin[s]', 'estado', 'q motor final [deg] ("multi")', 'phi pinza');
for i = 1:numel(sec.resumen)
    r = sec.resumen(i); xr = tarea_cobot(r.q_final, par);
    fprintf('%-3d %-28s %8.2f %-10s [%7.1f %7.1f %7.1f %7.1f]   %6.1f deg\n', i, r.nombre, r.t_fin, r.estado, ...
            rad2deg(r.q_final), rad2deg(xr(4)));
end
if sec.completa, fprintf('Secuencia completa en %.1f s.\n', sec.t(end));
else, fprintf('*** SECUENCIA DETENIDA: %s ***\n', sec.resumen(end).estado); end

%% 5. GRAFICAS
figure('Name','Angulos de motor','Color','w');
nombres = {'q1 (base)','q2 (hombro)','q3 (codo)','q4 (muneca)'};
for k = 1:4
    subplot(4,1,k); plot(sec.t, rad2deg(sec.q(k,:)), 'LineWidth',1.4); hold on; grid on;
    yline(rad2deg(par.q_min(k)), 'r--'); yline(rad2deg(par.q_max(k)), 'r--');
    ylabel([nombres{k} ' [deg]']);
end
xlabel('t [s]'); subplot(4,1,1); title('Comandos de motor (0 = reposo) y sus limites');

figure('Name','Trayectoria en 3D','Color','w');
plot3(sec.x(1,:), sec.x(2,:), sec.x(3,:), 'LineWidth',2); hold on; grid on; axis equal;
[X,Y] = meshgrid(-0.6:0.3:0.7);  surf(X, Y, g.z_piso*ones(size(X)), 'FaceAlpha',0.15, 'EdgeColor','none');
plot3(pieza(1),pieza(2),pieza(3),'gs','MarkerSize',12,'LineWidth',2);
plot3(entrega(1),entrega(2),entrega(3),'m^','MarkerSize',12,'LineWidth',2);
for qq = {q_reposo, q_trabajo, q_lista}
    [~, pk] = fk_cobot(qq{1}, par); plot3(pk(1,:), pk(2,:), pk(3,:), '-o', 'Color',[0.5 0.5 0.5]);
end
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]'); view(35,20);
legend('TCP','piso','pieza','entrega','reposo / trabajo / lista','Location','best');

%% 6. COMANDOS PARA EL ROBOT
fprintf('\nVUELTAS DE MOTOR al final de cada paso (comando 0x0C = offset_reposo + vueltas):\n');
for i = 1:numel(sec.resumen)
    fprintf('%-3d %-28s [%9.4f %9.4f %9.4f %9.4f]\n', i, sec.resumen(i).nombre, ...
            articular_a_vueltas_motor(sec.resumen(i).q_final, par));
end

%% 7. BRAZO VIRTUAL (Simscape): misma trayectoria, par de cada motor
usar_gemelo = true;   % requiere estar en la carpeta Exportacion_solid
if usar_gemelo && isfile('Final_assembly.slx')
    tau = mover_gemelo(sec, par);
    if ~isempty(tau)
        figure('Name','Par de los motores (gemelo)','Color','w');
        plot(tau.Time, reshape(tau.Data,[],4), 'LineWidth',1.3); grid on;
        xlabel('t [s]'); ylabel('par [N\cdotm]'); legend(nombres,'Location','best');
        title('Par que necesita cada motor durante la secuencia');
        P = abs(reshape(tau.Data,[],4));
        fprintf('\nPar maximo [N*m]: q1 %.2f | q2 %.2f | q3 %.2f | q4 %.2f\n', max(P));
    end
elseif usar_gemelo
    fprintf('\n(No encontre Final_assembly.slx: corre el script en la carpeta Exportacion_solid para ver el gemelo.)\n');
end

%% ======================= FUNCIONES =======================

function p = p_art(nombre, q_obj, sin_revisar, paralela)
    if nargin < 4, paralela = false; end
    p.nombre = nombre; p.tipo = 'art'; p.obj = q_obj(:); p.pinza = NaN; p.sin_revisar = sin_revisar;
    p.paralela = paralela;
end
function p = p_tarea(nombre, x_obj)
    p.nombre = nombre; p.tipo = 'tarea'; p.obj = x_obj(:); p.pinza = NaN; p.sin_revisar = 0; p.paralela = false;
end
function p = p_pinza(nombre, estado)
    p.nombre = nombre; p.tipo = 'pinza'; p.obj = nan(4,1); p.pinza = estado; p.sin_revisar = 0; p.paralela = false;
end
function s = texto(m)
    if isempty(m), s = 'ninguno'; else, s = m; end
end

function sec = ejecutar(par, q0, pasos)
% Ejecuta los pasos en orden, un periodo par.T a la vez (igual que en el micro).
    nmax = 200000; sec.t = zeros(1,nmax); sec.q = zeros(4,nmax); sec.x = zeros(4,nmax); sec.pinza = zeros(1,nmax);
    q = q0(:); t = 0; k = 0; pinza = 0; sec.completa = true;
    for i = 1:numel(pasos)
        p = pasos(i); estado = 'OK';
        switch p.tipo
            case 'art'     % perfil trapezoidal coordinado: todos los ejes llegan juntos
                dq = p.obj - q; D = max(abs(dq));
                if D > 0
                    Tm = duracion(D, par.v_art, par.a_art);
                    qa = q;
                    for n = 1:ceil(Tm/par.T)
                        s = avance(min(n*par.T, Tm), D, par.v_art, par.a_art)/D;
                        qn = qa + s*dq;
                        if p.paralela && par.muneca_paralela
                            qn(4) = q4_paralela(qn, par);   % la muneca compensa en todo el camino
                        end
                        if max(abs(qn - qa)) > p.sin_revisar
                            m = zona_prohibida(qn, par);
                            if ~isempty(m), estado = ['BLOQUEADO (' m ')']; break; end
                        end
                        q = qn; t = t + par.T; k = k + 1;
                        sec.t(k) = t; sec.q(:,k) = q; sec.x(:,k) = tarea_cobot(q,par); sec.pinza(k) = pinza;
                    end
                end
            case 'tarea'   % CLIK con PI
                est.integral = zeros(4,1); est.v = zeros(4,1); n_est = 0; llego = false;
                if par.muneca_paralela, n_tar = 3; else, n_tar = 4; end
                for n = 1:round(par.t_max_paso/par.T)
                    [q, est, info] = paso_controlador(q, est, p.obj, par);
                    t = t + par.T; k = k + 1;
                    sec.t(k) = t; sec.q(:,k) = q; sec.x(:,k) = tarea_cobot(q,par); sec.pinza(k) = pinza;
                    if ~isempty(info.bloqueo), estado = ['BLOQUEADO (' info.bloqueo ')']; break; end
                    if norm(info.eta(1:3)) <= par.tol_pos && (n_tar == 3 || abs(info.eta(4)) <= par.tol_phi)
                        n_est = n_est + 1; else, n_est = 0; end
                    if n_est*par.T >= par.t_estable, llego = true; break; end
                end
                if ~llego && strcmp(estado,'OK'), estado = 'NO LLEGO'; end
            case 'pinza'
                pinza = p.pinza;
                for n = 1:round(par.t_pinza/par.T)
                    t = t + par.T; k = k + 1;
                    sec.t(k) = t; sec.q(:,k) = q; sec.x(:,k) = tarea_cobot(q,par); sec.pinza(k) = pinza;
                end
        end
        sec.resumen(i) = struct('nombre',p.nombre,'t_fin',t,'estado',estado,'q_final',q,'pinza',pinza); %#ok<AGROW>
        if ~strcmp(estado,'OK'), sec.completa = false; break; end
    end
    sec.t = sec.t(1:k); sec.q = sec.q(:,1:k); sec.x = sec.x(:,1:k); sec.pinza = sec.pinza(1:k);
end

function [q, est, info] = paso_controlador(q, est, x_obj, par)
% UN periodo de control. Esta es la que se lleva al micro.
% Si el siguiente paso cae en zona prohibida, q NO cambia e info.bloqueo dice por que.
    if par.muneca_paralela
        [q, est, info] = paso_muneca_paralela(q, est, x_obj, par);  return;
    end
    x = tarea_cobot(q, par);
    eta = x - x_obj(:);  eta(4) = envolver_angulo(eta(4));
    switch par.ctrl
        case 'PI', u = -par.Kp*eta - par.KI*est.integral;
        case 'ST', u = -par.k1*sqrt(abs(eta)).*sign(eta) + est.v;
    end
    saturado = false;
    nv = norm(u(1:3));
    if nv > par.v_max, u(1:3) = u(1:3)*par.v_max/nv; saturado = true; end
    if abs(u(4)) > par.w_max, u(4) = sign(u(4))*par.w_max; saturado = true; end
    J = jacobiano_tarea(q, par);
    qd = (J.' / (J*J.' + par.lambda^2*eye(4))) * u;
    e = max(abs(qd)./par.qd_max);
    if e > 1, qd = qd/e; saturado = true; end
    if ~saturado
        est.integral = est.integral + eta*par.T;
        if isfield(est,'v'), est.v = est.v - par.k2*sign(eta)*par.T; end
    end
    q_nuevo = min(max(q + par.T*qd, par.q_min), par.q_max);   % limites articulares
    info.bloqueo = zona_prohibida(q_nuevo, par);              % piso, base, hombro
    if isempty(info.bloqueo), q = q_nuevo; end
    info.eta = eta; info.qd = qd;
end

function [q, est, info] = paso_muneca_paralela(q, est, x_obj, par)
% CLIK de 3 ejes: q1, q2, q3 llevan la punta a x_obj(1:3); q4 se calcula para que la
% pinza quede paralela al piso. Misma ley PI, misma pseudoinversa, ahora 3 x 3.
    p_obj = x_obj(1:3);
    x = tarea_cobot(q, par);
    eta = x(1:3) - p_obj(:);
    u = -par.Kp*eta - par.KI*est.integral(1:3);
    saturado = false;
    nv = norm(u);
    if nv > par.v_max, u = u*par.v_max/nv; saturado = true; end
    J = jacobiano_posicion(q, par);                       % 3 x 3: d(punta)/d(q1,q2,q3)
    qd3 = (J.' / (J*J.' + par.lambda^2*eye(3))) * u;
    e = max(abs(qd3)./par.qd_max(1:3));
    if e > 1, qd3 = qd3/e; saturado = true; end
    if ~saturado, est.integral(1:3) = est.integral(1:3) + eta*par.T; end
    q_nuevo = q;
    q_nuevo(1:3) = min(max(q(1:3) + par.T*qd3, par.q_min(1:3)), par.q_max(1:3));
    q_nuevo(4) = q4_paralela(q_nuevo, par);               % muneca: pinza paralela al piso
    info.bloqueo = zona_prohibida(q_nuevo, par);          % incluye el limite de q4
    if isempty(info.bloqueo), q = q_nuevo; end
    info.eta = [eta; 0]; info.qd = [qd3; (q_nuevo(4) - q(4))/par.T];
end

function q4 = q4_paralela(q, par)
% Despeja q4 para que theta2 + theta3 + theta4 = -phi_ref (pinza con inclinacion phi_ref).
    th = par.signo_dh(:).*q(:) + par.theta_off(:);
    th4 = envolver_angulo(-par.phi_ref - th(2) - th(3));
    q4 = envolver_angulo((th4 - par.theta_off(4))/par.signo_dh(4));   % entre -180 y 180
end

function J = jacobiano_posicion(q, par)
% Derivada de la punta respecto a q1, q2, q3 (con q4 ya amarrada a ellos).
    h = 1e-6; J = zeros(3,3);
    for k = 1:3
        qp = q(:); qm = q(:); qp(k) = qp(k) + h; qm(k) = qm(k) - h;
        qp(4) = q4_paralela(qp, par); qm(4) = q4_paralela(qm, par);
        xp = tarea_cobot(qp, par); xm = tarea_cobot(qm, par);
        J(:,k) = (xp(1:3) - xm(1:3))/(2*h);
    end
end

function m = zona_prohibida(q, par)
% '' si la postura es segura; si no, 'piso' | 'base' | 'hombro' | 'eslabon2' | 'limite'.
% Modelo de capsulas en el plano del brazo (el piso y la base son simetricos en q1,
% y el hombro gira con q1). Validado contra el CAD: es conservador.
    g = par.g;  m = '';
    if any(q < par.q_min - 1e-9) || any(q > par.q_max + 1e-9), m = 'limite'; return; end
    [P2, P3, P4, ~, u4, v4] = puntos_plano(q, par);
    u34 = (P3 - P4)/norm(P3 - P4);  E = P4 + g.L_tubo4*u4;
    pc = g.pinza_cuerpo;  pd = g.pinza_dedos;
    caps = {P3, P4, g.r_tubo3;  P4, P4 + g.L_muneca*u34, g.r_muneca;  P3, P3, g.r_codo3;
            P4, E, g.r_tubo4;
            P4 + pc(1)*u4 + pc(3)*v4, P4 + pc(2)*u4 + pc(3)*v4, pc(4);    % gripper: carcasa
            P4 + pd(1)*u4 + pd(3)*v4, P4 + pd(2)*u4 + pd(3)*v4, pd(4)};   % gripper: dedos
    B0 = [0; g.z_base];  B1 = [0; g.z_cuerpo];
    for c = 1:size(caps,1)
        a = caps{c,1}; b = caps{c,2}; r = caps{c,3};
        s = a + (b - a)*linspace(0,1,25);                          % 2 x 25 puntos
        if any(s(2,:) - r < g.z_piso + g.margen), m = 'piso'; return; end
        cerca = abs(s(1,:)) <= g.R_base + r;
        if any(s(2,cerca) - r < g.z_base + g.margen), m = 'base'; return; end
        dP2 = vecnorm(s - P2);  arriba = s(2,:) >= P2(2);
        if any(dP2(arriba) < r + g.r_hombro + g.margen) || ...
           any(dP2(~arriba) < r + g.r_hombro_abajo + g.margen) || ...
           any(dist_segmento(s, B0, B1) < r + g.r_cuerpo + g.margen)
            m = 'hombro'; return;
        end
    end
    % Eslabon 4 + gripper contra el eslabon 2 (siluetas del CAD)
    u2 = (P3 - P2)/norm(P3 - P2);  v2 = [u2(2); -u2(1)];
    S2 = P3 + u2*g.sil_L2(:,1).' + v2*g.sil_L2(:,2).';                % 2 x N2
    lim = 2*g.r_sil + g.margen;
    if min(vecnorm(S2 - P4)) > 0.31 + lim, return; end                % lejos: no hace falta
    S4 = P4 + u4*g.sil_L4(:,1).' + v4*g.sil_L4(:,2).';                % 2 x N4
    d2 = (S4(1,:).' - S2(1,:)).^2 + (S4(2,:).' - S2(2,:)).^2;
    if min(d2(:)) < lim^2, m = 'eslabon2'; end
end

function d = dist_segmento(P, A, B)
    AB = B - A;  t = max(0, min(1, (AB.'*(P - A))/(AB.'*AB)));
    d = vecnorm(P - (A + AB*t));
end

function [P2, P3, P4, Ptcp, u4, v4] = puntos_plano(q, par)
% Puntos en el plano del brazo: [distancia horizontal al eje q1; altura z].
    th = par.signo_dh(:).*q(:) + par.theta_off(:);
    e2 = -th(2);  e3 = e2 - th(3);  e4 = e3 - th(4);
    P2 = [0; par.d(1)];
    P3 = P2 + par.a(2)*[cos(e2); sin(e2)];
    P4 = P3 + par.a(3)*[cos(e3); sin(e3)];
    u4 = [cos(e4); sin(e4)];           % a lo largo de la pinza
    v4 = [sin(e4); -cos(e4)];          % "abajo" de la pinza (eje y4 de la DH)
    Ptcp = P4 + par.a(4)*u4;
end

function x = tarea_cobot(q, par)
% x = [x; y; z; phi]. phi: angulo de la pinza en el plano del brazo (0 horizontal, -90 abajo).
    T = fk_cobot(q, par);
    th = par.signo_dh(:).*q(:) + par.theta_off(:);
    x = [T(1:3,4); envolver_angulo(-(th(2) + th(3) + th(4)))];
end

function [T, puntos] = fk_cobot(q, par)
    th = par.signo_dh(:).*q(:) + par.theta_off(:);
    T = eye(4); puntos = zeros(3,5);
    for i = 1:4
        T = T*dh_estandar(par.a(i), par.alpha(i), par.d(i), th(i));
        puntos(:,i+1) = T(1:3,4);
    end
end

function J = jacobiano_tarea(q, par)
    h = 1e-6; J = zeros(4,4);
    for k = 1:4
        dq = zeros(4,1); dq(k) = h;
        dx = tarea_cobot(q(:)+dq, par) - tarea_cobot(q(:)-dq, par);
        dx(4) = envolver_angulo(dx(4));
        J(:,k) = dx/(2*h);
    end
end

function T = dh_estandar(a, alpha, d, theta)
    ct = cos(theta); st = sin(theta); ca = cos(alpha); sa = sin(alpha);
    T = [ct, -st*ca,  st*sa, a*ct;  st, ct*ca, -ct*sa, a*st;  0, sa, ca, d;  0 0 0 1];
end

function a = envolver_angulo(a)
    a = atan2(sin(a), cos(a));
end

function v = articular_a_vueltas_motor(q, par)
    v = par.offset_motor_vueltas + par.signo_real.*q(:)*par.relacion/(2*pi);
end

function T = duracion(D, v, a)
    if D > v^2/a, T = D/v + v/a; else, T = 2*sqrt(D/a); end
end

function x = avance(t, D, v, a)
% Distancia recorrida en un perfil trapezoidal de longitud D.
    T = duracion(D, v, a);
    if D > v^2/a, ta = v/a; vp = v; else, ta = sqrt(D/a); vp = a*ta; end
    if t <= ta,          x = 0.5*a*t^2;
    elseif t <= T - ta,  x = 0.5*a*ta^2 + vp*(t - ta);
    elseif t < T,        x = D - 0.5*a*(T - t)^2;
    else,                x = D;
    end
end

function corregir_masa_motores()
% El GIM8108-48 pesa 0.7627 kg (ficha). En la exportacion del 24-nov el motor salio con
% 0.248 kg (cambio su material en SolidWorks): se escala su masa e inercias en smiData.
    s = evalin('base', 'smiData');
    for i = 1:numel(s.Solid)
        if contains(s.Solid(i).ID, '8108-48') && abs(s.Solid(i).mass - 0.7627) > 0.01
            k = 0.7627/s.Solid(i).mass;
            s.Solid(i).mass = 0.7627;  s.Solid(i).MoI = k*s.Solid(i).MoI;  s.Solid(i).PoI = k*s.Solid(i).PoI;
        end
    end
    assignin('base', 'smiData', s);
end

function tau = mover_gemelo(sec, par)
% Mueve el modelo de Simscape con la trayectoria (angulos de motor -> coordenadas del modelo).
    tau = [];
    % Relacion verificada con el CAD: q_modelo = q_modelo_reposo - q_motor
    q_mod_reposo = [118.486; 60.208; -2.06; 0];      % [deg] (q4: muneca a 180 deg en reposo)
    Qm = q_mod_reposo - rad2deg([sec.q(:,1), sec.q]);   % se repite la primera muestra en t = 0
    t  = [0; sec.t(:)];
    for k = 1:4, assignin('base', sprintf('ref_q%d',k), [t, deg2rad(Qm(k,:)).']); end
    mdl = 'Final_assembly'; nuevo = 'Final_assembly_cobot';
    if bdIsLoaded(nuevo), close_system(nuevo,0); end
    if bdIsLoaded(mdl),   close_system(mdl,0);   end
    load_system(mdl);
    if ~evalin('base','exist(''smiData'',''var'')'), evalin('base',['run(''' mdl '_DataFile.m'')']); end
    corregir_masa_motores();                 % el GIM8108-48 pesa 0.7627 kg
    juntas = {'Revolute_Joint','Revolute_Joint1','Revolute_Joint2','Revolute_Joint3'};
    % Revision: con la exportacion del 24-nov (gripper) la pose del CAD tiene estos angulos de
    % motor; si el modelo importado no cuadra con q_mod_reposo, se avisa.
    q_export = [-151.960; -25.619; -1.514; -86.327];          % [deg] calculados del XML
    pe = zeros(4,1);
    for k = 1:4
        blk = [mdl '/' juntas{k}];
        pe(k) = evalin('base', get_param(blk,'PositionTargetValue'));
        if strcmp(get_param(blk,'PositionTargetValueUnits'),'rad'), pe(k) = rad2deg(pe(k)); end
    end
    dif = mod(pe + q_export - q_mod_reposo + 180, 360) - 180;
    if any(abs(dif) > 0.5)
        warning(['El modelo de Simscape no cuadra con q_mod_reposo (diferencia [%s] deg). ' ...
                 'Si exportaste otra vez desde SolidWorks en otra pose, es normal: revisa el reposo ' ...
                 'en el Mechanics Explorer.'], num2str(dif.', '%.1f '));
    end
    pos = cell2mat(get_param(find_system(mdl,'SearchDepth',1,'Type','Block'),'Position'));
    x0 = max(pos(:,3)) + 150;
    add_block('simulink/Signal Routing/Mux',[mdl '/Mux_par'],'Inputs','4','Position',[x0 100 x0+5 260]);
    add_block('simulink/Sinks/To Workspace',[mdl '/Log_par'],'VariableName','tau','SaveFormat','Timeseries', ...
              'Position',[x0+60 165 x0+140 195]);
    add_line(mdl,'Mux_par/1','Log_par/1','autorouting','on');
    phM = get_param([mdl '/Mux_par'],'PortHandles');
    for k = 1:4
        blk = [mdl '/' juntas{k}];
        set_param(blk,'PositionTargetSpecify','off','TorqueActuationMode','ComputedTorque', ...
                      'MotionActuationMode','InputMotion','SenseTorqueForce','on');
        p = get_param(blk,'Position');
        src = sprintf('%s/Ref_q%d',mdl,k); s2ps = sprintf('%s/S2PS_q%d',mdl,k); ps2s = sprintf('%s/PS2S_q%d',mdl,k);
        add_block('simulink/Sources/From Workspace',src,'VariableName',sprintf('ref_q%d',k), ...
                  'Interpolate','on','OutputAfterFinalValue','Holding final value','Position',[p(1)-200 p(4)+40 p(1)-150 p(4)+70]);
        add_block('nesl_utility/Simulink-PS Converter',s2ps,'Position',[p(1)-110 p(4)+40 p(1)-80 p(4)+70]);
        add_block('nesl_utility/PS-Simulink Converter',ps2s,'Position',[p(3)+60 p(4)+40 p(3)+90 p(4)+70]);
        fijar(s2ps,'Unit','rad'); fijar(s2ps,'FilteringAndDerivatives','filter');
        fijar(s2ps,'SimscapeFilterOrder','2'); fijar(s2ps,'InputFilterTimeConstant','0.01');
        fijar(ps2s,'Unit','N*m');
        ph = get_param(blk,'PortHandles');
        inQ  = ph.LConn(arrayfun(@(h) get_param(h,'Line') == -1, ph.LConn));
        outT = ph.RConn(arrayfun(@(h) get_param(h,'Line') == -1, ph.RConn));
        phS = get_param(src,'PortHandles'); phA = get_param(s2ps,'PortHandles'); phB = get_param(ps2s,'PortHandles');
        add_line(mdl,phS.Outport(1),phA.Inport(1),'autorouting','on');
        add_line(mdl,phA.RConn(1),inQ,'autorouting','on');
        add_line(mdl,outT,phB.LConn(1),'autorouting','on');
        add_line(mdl,phB.Outport(1),phM.Inport(k),'autorouting','on');
    end
    try   % piso visual
        add_block(sprintf('sm_lib/Frames and\nTransforms/Rigid\nTransform'),[mdl '/T_piso'],'Position',[40 520 80 560]);
        set_param([mdl '/T_piso'],'TranslationMethod','Cartesian','TranslationCartesianOffset', ...
                  sprintf('[0 %g 0]', par.g.z_piso - 0.005),'TranslationCartesianOffsetUnits','m');
        add_block('sm_lib/Body Elements/Brick Solid',[mdl '/Piso'],'Position',[120 520 160 560]);
        fijar([mdl '/Piso'],'BrickDimensions','[1.6 0.01 1.6]'); fijar([mdl '/Piso'],'BrickDimensionsUnits','m');
        phW = get_param([mdl '/World_Frame'],'PortHandles'); phT = get_param([mdl '/T_piso'],'PortHandles');
        phP = get_param([mdl '/Piso'],'PortHandles');
        add_line(mdl,phW.RConn(1),phT.LConn(1),'autorouting','on');
        add_line(mdl,phT.RConn(1),phP.RConn(1),'autorouting','on');
    catch e
        warning('Sin piso visual: %s', e.message);
    end
    if isfile([nuevo '.slx']), delete([nuevo '.slx']); end
    save_system(mdl, nuevo);
    set_param(nuevo,'StopTime',num2str(t(end)));
    out = sim(nuevo,'ReturnWorkspaceOutputs','on');
    tau = out.tau;
end

function fijar(b, p, v)
    try, set_param(b,p,v); catch e, warning('No pude fijar %s en %s (%s).', p, b, e.message); end
end

function [S2, S4] = siluetas_cad()
% Siluetas del CAD (exportacion con Gripper_New) en el plano del brazo, celdas de 5 mm [m].
% S2: eslabon 2 en su marco DH 2.  S4: eslabon 4 + gripper, x desde el eje de q4, y = eje y4.
S2 = [ ...
    -0.4625 -0.0175;  -0.4625 -0.0125;  -0.4625 -0.0075;  -0.4625 -0.0025;  -0.4625 0.0025;  -0.4625 0.0075;  -0.4625 0.0125;  -0.4575 -0.0275;
    -0.4575 -0.0225;  -0.4575 -0.0175;  -0.4575 -0.0125;  -0.4575 -0.0075;  -0.4575 -0.0025;  -0.4575 0.0025;  -0.4575 0.0075;  -0.4575 0.0125;
    -0.4575 0.0175;  -0.4575 0.0225;  -0.4525 -0.0275;  -0.4525 -0.0225;  -0.4525 -0.0175;  -0.4525 -0.0125;  -0.4525 -0.0075;  -0.4525 -0.0025;
    -0.4525 0.0025;  -0.4525 0.0075;  -0.4525 0.0125;  -0.4525 0.0175;  -0.4525 0.0225;  -0.4525 0.0275;  -0.4525 0.0325;  -0.4525 0.0375;
    -0.4475 -0.0325;  -0.4475 -0.0275;  -0.4475 -0.0225;  -0.4475 -0.0175;  -0.4475 -0.0125;  -0.4475 -0.0075;  -0.4475 -0.0025;  -0.4475 0.0025;
    -0.4475 0.0075;  -0.4475 0.0125;  -0.4475 0.0175;  -0.4475 0.0225;  -0.4475 0.0275;  -0.4475 0.0325;  -0.4475 0.0375;  -0.4425 -0.0375;
    -0.4425 -0.0325;  -0.4425 -0.0275;  -0.4425 -0.0225;  -0.4425 -0.0175;  -0.4425 -0.0125;  -0.4425 -0.0075;  -0.4425 -0.0025;  -0.4425 0.0025;
    -0.4425 0.0075;  -0.4425 0.0125;  -0.4425 0.0175;  -0.4425 0.0225;  -0.4425 0.0275;  -0.4425 0.0325;  -0.4425 0.0375;  -0.4375 -0.0425;
    -0.4375 -0.0375;  -0.4375 -0.0325;  -0.4375 -0.0275;  -0.4375 -0.0225;  -0.4375 -0.0175;  -0.4375 -0.0125;  -0.4375 -0.0075;  -0.4375 -0.0025;
    -0.4375 0.0025;  -0.4375 0.0075;  -0.4375 0.0125;  -0.4375 0.0175;  -0.4375 0.0225;  -0.4375 0.0275;  -0.4375 0.0325;  -0.4375 0.0375;
    -0.4375 0.0425;  -0.4325 -0.0475;  -0.4325 -0.0425;  -0.4325 -0.0375;  -0.4325 -0.0325;  -0.4325 -0.0275;  -0.4325 -0.0225;  -0.4325 -0.0175;
    -0.4325 -0.0125;  -0.4325 -0.0075;  -0.4325 -0.0025;  -0.4325 0.0025;  -0.4325 0.0075;  -0.4325 0.0125;  -0.4325 0.0175;  -0.4325 0.0225;
    -0.4325 0.0275;  -0.4325 0.0325;  -0.4325 0.0375;  -0.4325 0.0425;  -0.4275 -0.0475;  -0.4275 -0.0425;  -0.4275 -0.0375;  -0.4275 -0.0325;
    -0.4275 -0.0275;  -0.4275 -0.0225;  -0.4275 -0.0175;  -0.4275 -0.0125;  -0.4275 -0.0075;  -0.4275 -0.0025;  -0.4275 0.0025;  -0.4275 0.0075;
    -0.4275 0.0125;  -0.4275 0.0175;  -0.4275 0.0225;  -0.4275 0.0275;  -0.4275 0.0325;  -0.4275 0.0375;  -0.4275 0.0425;  -0.4225 -0.0475;
    -0.4225 -0.0425;  -0.4225 -0.0375;  -0.4225 -0.0325;  -0.4225 -0.0275;  -0.4225 -0.0225;  -0.4225 -0.0175;  -0.4225 -0.0125;  -0.4225 -0.0075;
    -0.4225 -0.0025;  -0.4225 0.0025;  -0.4225 0.0075;  -0.4225 0.0125;  -0.4225 0.0175;  -0.4225 0.0225;  -0.4225 0.0275;  -0.4225 0.0325;
    -0.4225 0.0375;  -0.4225 0.0425;  -0.4225 0.0475;  -0.4175 -0.0475;  -0.4175 -0.0425;  -0.4175 -0.0375;  -0.4175 -0.0325;  -0.4175 -0.0275;
    -0.4175 -0.0225;  -0.4175 -0.0175;  -0.4175 -0.0125;  -0.4175 -0.0075;  -0.4175 -0.0025;  -0.4175 0.0025;  -0.4175 0.0075;  -0.4175 0.0125;
    -0.4175 0.0175;  -0.4175 0.0225;  -0.4175 0.0275;  -0.4175 0.0325;  -0.4175 0.0375;  -0.4175 0.0425;  -0.4175 0.0475;  -0.4125 -0.0475;
    -0.4125 -0.0425;  -0.4125 -0.0375;  -0.4125 -0.0325;  -0.4125 -0.0275;  -0.4125 -0.0225;  -0.4125 -0.0175;  -0.4125 -0.0125;  -0.4125 -0.0075;
    -0.4125 -0.0025;  -0.4125 0.0025;  -0.4125 0.0075;  -0.4125 0.0125;  -0.4125 0.0175;  -0.4125 0.0225;  -0.4125 0.0275;  -0.4125 0.0325;
    -0.4125 0.0375;  -0.4125 0.0425;  -0.4125 0.0475;  -0.4075 -0.0425;  -0.4075 -0.0375;  -0.4075 -0.0325;  -0.4075 -0.0275;  -0.4075 -0.0225;
    -0.4075 -0.0175;  -0.4075 -0.0125;  -0.4075 -0.0075;  -0.4075 -0.0025;  -0.4075 0.0025;  -0.4075 0.0075;  -0.4075 0.0125;  -0.4075 0.0175;
    -0.4075 0.0225;  -0.4075 0.0275;  -0.4075 0.0325;  -0.4075 0.0375;  -0.4075 0.0425;  -0.4075 0.0475;  -0.4025 -0.0425;  -0.4025 -0.0375;
    -0.4025 -0.0325;  -0.4025 -0.0275;  -0.4025 -0.0225;  -0.4025 -0.0175;  -0.4025 -0.0125;  -0.4025 -0.0075;  -0.4025 -0.0025;  -0.4025 0.0025;
    -0.4025 0.0075;  -0.4025 0.0125;  -0.4025 0.0175;  -0.4025 0.0225;  -0.4025 0.0275;  -0.4025 0.0325;  -0.4025 0.0375;  -0.4025 0.0425;
    -0.3975 -0.0425;  -0.3975 -0.0375;  -0.3975 -0.0325;  -0.3975 -0.0275;  -0.3975 -0.0225;  -0.3975 -0.0175;  -0.3975 -0.0125;  -0.3975 -0.0075;
    -0.3975 -0.0025;  -0.3975 0.0025;  -0.3975 0.0075;  -0.3975 0.0125;  -0.3975 0.0175;  -0.3975 0.0225;  -0.3975 0.0275;  -0.3975 0.0325;
    -0.3975 0.0375;  -0.3975 0.0425;  -0.3925 -0.0375;  -0.3925 -0.0325;  -0.3925 -0.0275;  -0.3925 -0.0225;  -0.3925 -0.0175;  -0.3925 -0.0125;
    -0.3925 -0.0075;  -0.3925 -0.0025;  -0.3925 0.0025;  -0.3925 0.0075;  -0.3925 0.0125;  -0.3925 0.0175;  -0.3925 0.0225;  -0.3925 0.0275;
    -0.3925 0.0325;  -0.3925 0.0375;  -0.3875 -0.0375;  -0.3875 -0.0325;  -0.3875 -0.0275;  -0.3875 -0.0225;  -0.3875 -0.0175;  -0.3875 -0.0125;
    -0.3875 -0.0075;  -0.3875 -0.0025;  -0.3875 0.0025;  -0.3875 0.0075;  -0.3875 0.0125;  -0.3875 0.0175;  -0.3875 0.0225;  -0.3875 0.0275;
    -0.3875 0.0325;  -0.3875 0.0375;  -0.3825 -0.0375;  -0.3825 -0.0325;  -0.3825 -0.0275;  -0.3825 -0.0225;  -0.3825 -0.0175;  -0.3825 -0.0125;
    -0.3825 -0.0075;  -0.3825 -0.0025;  -0.3825 0.0025;  -0.3825 0.0075;  -0.3825 0.0125;  -0.3825 0.0175;  -0.3825 0.0225;  -0.3825 0.0275;
    -0.3825 0.0325;  -0.3825 0.0375;  -0.3775 -0.0225;  -0.3775 -0.0175;  -0.3775 -0.0125;  -0.3775 -0.0075;  -0.3775 -0.0025;  -0.3775 0.0025;
    -0.3775 0.0075;  -0.3775 0.0125;  -0.3775 0.0175;  -0.3775 0.0225;  -0.3775 0.0275;  -0.3775 0.0325;  -0.3775 0.0375;  -0.3775 0.0425;
    -0.3725 -0.0175;  -0.3725 -0.0125;  -0.3725 -0.0075;  -0.3725 -0.0025;  -0.3725 0.0025;  -0.3725 0.0075;  -0.3725 0.0125;  -0.3725 0.0175;
    -0.3725 0.0225;  -0.3725 0.0275;  -0.3725 0.0325;  -0.3725 0.0375;  -0.3725 0.0425;  -0.3675 -0.0125;  -0.3675 -0.0075;  -0.3675 -0.0025;
    -0.3675 0.0025;  -0.3675 0.0075;  -0.3675 0.0125;  -0.3675 0.0175;  -0.3675 0.0225;  -0.3675 0.0275;  -0.3675 0.0325;  -0.3675 0.0375;
    -0.3675 0.0425;  -0.3625 -0.0125;  -0.3625 -0.0075;  -0.3625 -0.0025;  -0.3625 0.0025;  -0.3625 0.0075;  -0.3625 0.0125;  -0.3625 0.0175;
    -0.3625 0.0225;  -0.3625 0.0275;  -0.3625 0.0325;  -0.3625 0.0375;  -0.3625 0.0425;  -0.3575 -0.0125;  -0.3575 -0.0075;  -0.3575 -0.0025;
    -0.3575 0.0025;  -0.3575 0.0075;  -0.3575 0.0125;  -0.3575 0.0175;  -0.3575 0.0225;  -0.3575 0.0275;  -0.3575 0.0325;  -0.3575 0.0375;
    -0.3575 0.0425;  -0.3575 0.0475;  -0.3525 -0.0075;  -0.3525 -0.0025;  -0.3525 0.0025;  -0.3525 0.0075;  -0.3525 0.0125;  -0.3525 0.0175;
    -0.3525 0.0225;  -0.3525 0.0275;  -0.3525 0.0325;  -0.3525 0.0375;  -0.3525 0.0425;  -0.3525 0.0475;  -0.3475 -0.0075;  -0.3475 -0.0025;
    -0.3475 0.0025;  -0.3475 0.0075;  -0.3475 0.0125;  -0.3475 0.0175;  -0.3475 0.0225;  -0.3475 0.0275;  -0.3475 0.0325;  -0.3475 0.0375;
    -0.3475 0.0425;  -0.3475 0.0475;  -0.3425 -0.0075;  -0.3425 -0.0025;  -0.3425 0.0025;  -0.3425 0.0075;  -0.3425 0.0125;  -0.3425 0.0175;
    -0.3425 0.0225;  -0.3425 0.0275;  -0.3425 0.0325;  -0.3425 0.0375;  -0.3425 0.0425;  -0.3375 -0.0025;  -0.3375 0.0025;  -0.3375 0.0075;
    -0.3375 0.0125;  -0.3375 0.0175;  -0.3375 0.0225;  -0.3375 0.0275;  -0.3375 0.0325;  -0.3375 0.0375;  -0.3375 0.0425;  -0.3325 -0.0025;
    -0.3325 0.0025;  -0.3325 0.0075;  -0.3325 0.0125;  -0.3325 0.0175;  -0.3325 0.0225;  -0.3325 0.0275;  -0.3325 0.0325;  -0.3325 0.0375;
    -0.3325 0.0425;  -0.3325 0.0475;  -0.3275 0.0075;  -0.3275 0.0125;  -0.3275 0.0175;  -0.3275 0.0225;  -0.3275 0.0275;  -0.3275 0.0325;
    -0.3275 0.0375;  -0.3275 0.0425;  -0.3275 0.0475;  -0.3225 0.0075;  -0.3225 0.0125;  -0.3225 0.0175;  -0.3225 0.0225;  -0.3225 0.0275;
    -0.3225 0.0325;  -0.3225 0.0375;  -0.3225 0.0425;  -0.3225 0.0475;  -0.3175 0.0125;  -0.3175 0.0175;  -0.3175 0.0225;  -0.3175 0.0275;
    -0.3175 0.0325;  -0.3175 0.0375;  -0.3175 0.0425;  -0.3175 0.0475;  -0.3125 0.0125;  -0.3125 0.0175;  -0.3125 0.0225;  -0.3125 0.0275;
    -0.3125 0.0325;  -0.3125 0.0375;  -0.3125 0.0425;  -0.3125 0.0475;  -0.3125 0.0525;  -0.3075 0.0125;  -0.3075 0.0175;  -0.3075 0.0225;
    -0.3075 0.0275;  -0.3075 0.0325;  -0.3075 0.0375;  -0.3075 0.0425;  -0.3075 0.0475;  -0.3075 0.0525;  -0.3025 0.0175;  -0.3025 0.0225;
    -0.3025 0.0275;  -0.3025 0.0325;  -0.3025 0.0375;  -0.3025 0.0425;  -0.3025 0.0475;  -0.3025 0.0525;  -0.2975 0.0175;  -0.2975 0.0225;
    -0.2975 0.0275;  -0.2975 0.0325;  -0.2975 0.0375;  -0.2975 0.0425;  -0.2975 0.0475;  -0.2975 0.0525;  -0.2975 0.0575;  -0.2925 0.0175;
    -0.2925 0.0225;  -0.2925 0.0275;  -0.2925 0.0325;  -0.2925 0.0375;  -0.2925 0.0425;  -0.2925 0.0475;  -0.2925 0.0525;  -0.2925 0.0575;
    -0.2875 0.0175;  -0.2875 0.0225;  -0.2875 0.0275;  -0.2875 0.0325;  -0.2875 0.0375;  -0.2875 0.0425;  -0.2875 0.0475;  -0.2875 0.0525;
    -0.2875 0.0575;  -0.2825 0.0225;  -0.2825 0.0275;  -0.2825 0.0325;  -0.2825 0.0375;  -0.2825 0.0425;  -0.2825 0.0475;  -0.2825 0.0525;
    -0.2825 0.0575;  -0.2825 0.0625;  -0.2775 0.0225;  -0.2775 0.0275;  -0.2775 0.0325;  -0.2775 0.0375;  -0.2775 0.0425;  -0.2775 0.0475;
    -0.2775 0.0525;  -0.2775 0.0575;  -0.2775 0.0625;  -0.2725 0.0225;  -0.2725 0.0275;  -0.2725 0.0325;  -0.2725 0.0375;  -0.2725 0.0425;
    -0.2725 0.0475;  -0.2725 0.0525;  -0.2725 0.0575;  -0.2725 0.0625;  -0.2675 0.0225;  -0.2675 0.0275;  -0.2675 0.0325;  -0.2675 0.0375;
    -0.2675 0.0425;  -0.2675 0.0475;  -0.2675 0.0525;  -0.2675 0.0575;  -0.2675 0.0625;  -0.2625 0.0275;  -0.2625 0.0325;  -0.2625 0.0375;
    -0.2625 0.0425;  -0.2625 0.0475;  -0.2625 0.0525;  -0.2625 0.0575;  -0.2625 0.0625;  -0.2625 0.0675;  -0.2575 0.0275;  -0.2575 0.0325;
    -0.2575 0.0375;  -0.2575 0.0425;  -0.2575 0.0475;  -0.2575 0.0525;  -0.2575 0.0575;  -0.2575 0.0625;  -0.2575 0.0675;  -0.2525 0.0275;
    -0.2525 0.0325;  -0.2525 0.0375;  -0.2525 0.0425;  -0.2525 0.0475;  -0.2525 0.0525;  -0.2525 0.0575;  -0.2525 0.0625;  -0.2525 0.0675;
    -0.2475 0.0325;  -0.2475 0.0375;  -0.2475 0.0425;  -0.2475 0.0475;  -0.2475 0.0525;  -0.2475 0.0575;  -0.2475 0.0625;  -0.2475 0.0675;
    -0.2475 0.0725;  -0.2425 0.0325;  -0.2425 0.0375;  -0.2425 0.0425;  -0.2425 0.0475;  -0.2425 0.0525;  -0.2425 0.0575;  -0.2425 0.0625;
    -0.2425 0.0675;  -0.2425 0.0725;  -0.2375 0.0325;  -0.2375 0.0375;  -0.2375 0.0425;  -0.2375 0.0475;  -0.2375 0.0525;  -0.2375 0.0575;
    -0.2375 0.0625;  -0.2375 0.0675;  -0.2375 0.0725;  -0.2325 0.0375;  -0.2325 0.0425;  -0.2325 0.0475;  -0.2325 0.0525;  -0.2325 0.0575;
    -0.2325 0.0625;  -0.2325 0.0675;  -0.2325 0.0725;  -0.2275 0.0375;  -0.2275 0.0425;  -0.2275 0.0475;  -0.2275 0.0525;  -0.2275 0.0575;
    -0.2275 0.0625;  -0.2275 0.0675;  -0.2275 0.0725;  -0.2275 0.0775;  -0.2225 0.0375;  -0.2225 0.0425;  -0.2225 0.0475;  -0.2225 0.0525;
    -0.2225 0.0575;  -0.2225 0.0625;  -0.2225 0.0675;  -0.2225 0.0725;  -0.2225 0.0775;  -0.2175 0.0425;  -0.2175 0.0475;  -0.2175 0.0525;
    -0.2175 0.0575;  -0.2175 0.0625;  -0.2175 0.0675;  -0.2175 0.0725;  -0.2175 0.0775;  -0.2175 0.0825;  -0.2125 0.0425;  -0.2125 0.0475;
    -0.2125 0.0525;  -0.2125 0.0575;  -0.2125 0.0625;  -0.2125 0.0675;  -0.2125 0.0725;  -0.2125 0.0775;  -0.2125 0.0825;  -0.2075 0.0425;
    -0.2075 0.0475;  -0.2075 0.0525;  -0.2075 0.0575;  -0.2075 0.0625;  -0.2075 0.0675;  -0.2075 0.0725;  -0.2075 0.0775;  -0.2075 0.0825;
    -0.2025 0.0475;  -0.2025 0.0525;  -0.2025 0.0575;  -0.2025 0.0625;  -0.2025 0.0675;  -0.2025 0.0725;  -0.2025 0.0775;  -0.2025 0.0825;
    -0.1975 0.0475;  -0.1975 0.0525;  -0.1975 0.0575;  -0.1975 0.0625;  -0.1975 0.0675;  -0.1975 0.0725;  -0.1975 0.0775;  -0.1975 0.0825;
    -0.1975 0.0875;  -0.1925 0.0475;  -0.1925 0.0525;  -0.1925 0.0575;  -0.1925 0.0625;  -0.1925 0.0675;  -0.1925 0.0725;  -0.1925 0.0775;
    -0.1925 0.0825;  -0.1925 0.0875;  -0.1875 0.0475;  -0.1875 0.0525;  -0.1875 0.0575;  -0.1875 0.0625;  -0.1875 0.0675;  -0.1875 0.0725;
    -0.1875 0.0775;  -0.1875 0.0825;  -0.1875 0.0875;  -0.1825 0.0525;  -0.1825 0.0575;  -0.1825 0.0625;  -0.1825 0.0675;  -0.1825 0.0725;
    -0.1825 0.0775;  -0.1825 0.0825;  -0.1825 0.0875;  -0.1825 0.0925;  -0.1775 0.0525;  -0.1775 0.0575;  -0.1775 0.0625;  -0.1775 0.0675;
    -0.1775 0.0725;  -0.1775 0.0775;  -0.1775 0.0825;  -0.1775 0.0875;  -0.1775 0.0925;  -0.1725 0.0525;  -0.1725 0.0575;  -0.1725 0.0625;
    -0.1725 0.0675;  -0.1725 0.0725;  -0.1725 0.0775;  -0.1725 0.0825;  -0.1725 0.0875;  -0.1725 0.0925;  -0.1675 0.0575;  -0.1675 0.0625;
    -0.1675 0.0675;  -0.1675 0.0725;  -0.1675 0.0775;  -0.1675 0.0825;  -0.1675 0.0875;  -0.1675 0.0925;  -0.1675 0.0975;  -0.1625 0.0575;
    -0.1625 0.0625;  -0.1625 0.0675;  -0.1625 0.0725;  -0.1625 0.0775;  -0.1625 0.0825;  -0.1625 0.0875;  -0.1625 0.0925;  -0.1625 0.0975;
    -0.1575 0.0575;  -0.1575 0.0625;  -0.1575 0.0675;  -0.1575 0.0725;  -0.1575 0.0775;  -0.1575 0.0825;  -0.1575 0.0875;  -0.1575 0.0925;
    -0.1575 0.0975;  -0.1525 0.0625;  -0.1525 0.0675;  -0.1525 0.0725;  -0.1525 0.0775;  -0.1525 0.0825;  -0.1525 0.0875;  -0.1525 0.0925;
    -0.1525 0.0975;  -0.1475 0.0625;  -0.1475 0.0675;  -0.1475 0.0725;  -0.1475 0.0775;  -0.1475 0.0825;  -0.1475 0.0875;  -0.1475 0.0925;
    -0.1475 0.0975;  -0.1475 0.1025;  -0.1425 0.0625;  -0.1425 0.0675;  -0.1425 0.0725;  -0.1425 0.0775;  -0.1425 0.0825;  -0.1425 0.0875;
    -0.1425 0.0925;  -0.1425 0.0975;  -0.1425 0.1025;  -0.1375 0.0625;  -0.1375 0.0675;  -0.1375 0.0725;  -0.1375 0.0775;  -0.1375 0.0825;
    -0.1375 0.0875;  -0.1375 0.0925;  -0.1375 0.0975;  -0.1375 0.1025;  -0.1325 0.0675;  -0.1325 0.0725;  -0.1325 0.0775;  -0.1325 0.0825;
    -0.1325 0.0875;  -0.1325 0.0925;  -0.1325 0.0975;  -0.1325 0.1025;  -0.1325 0.1075;  -0.1275 0.0675;  -0.1275 0.0725;  -0.1275 0.0775;
    -0.1275 0.0825;  -0.1275 0.0875;  -0.1275 0.0925;  -0.1275 0.0975;  -0.1275 0.1025;  -0.1275 0.1075;  -0.1225 0.0675;  -0.1225 0.0725;
    -0.1225 0.0775;  -0.1225 0.0825;  -0.1225 0.0875;  -0.1225 0.0925;  -0.1225 0.0975;  -0.1225 0.1025;  -0.1225 0.1075;  -0.1175 0.0725;
    -0.1175 0.0775;  -0.1175 0.0825;  -0.1175 0.0875;  -0.1175 0.0925;  -0.1175 0.0975;  -0.1175 0.1025;  -0.1175 0.1075;  -0.1175 0.1125;
    -0.1125 0.0725;  -0.1125 0.0775;  -0.1125 0.0825;  -0.1125 0.0875;  -0.1125 0.0925;  -0.1125 0.0975;  -0.1125 0.1025;  -0.1125 0.1075;
    -0.1125 0.1125;  -0.1075 0.0725;  -0.1075 0.0775;  -0.1075 0.0825;  -0.1075 0.0875;  -0.1075 0.0925;  -0.1075 0.0975;  -0.1075 0.1025;
    -0.1075 0.1075;  -0.1075 0.1125;  -0.1025 0.0725;  -0.1025 0.0775;  -0.1025 0.0825;  -0.1025 0.0875;  -0.1025 0.0925;  -0.1025 0.0975;
    -0.1025 0.1025;  -0.1025 0.1075;  -0.1025 0.1125;  -0.0975 0.0775;  -0.0975 0.0825;  -0.0975 0.0875;  -0.0975 0.0925;  -0.0975 0.0975;
    -0.0975 0.1025;  -0.0975 0.1075;  -0.0975 0.1125;  -0.0975 0.1175;  -0.0925 0.0775;  -0.0925 0.0825;  -0.0925 0.0875;  -0.0925 0.0925;
    -0.0925 0.0975;  -0.0925 0.1025;  -0.0925 0.1075;  -0.0925 0.1125;  -0.0925 0.1175;  -0.0925 0.1275;  -0.0925 0.1325;  -0.0875 0.0775;
    -0.0875 0.0825;  -0.0875 0.0875;  -0.0875 0.0925;  -0.0875 0.0975;  -0.0875 0.1025;  -0.0875 0.1075;  -0.0875 0.1125;  -0.0875 0.1175;
    -0.0875 0.1225;  -0.0875 0.1275;  -0.0875 0.1325;  -0.0875 0.1375;  -0.0825 0.0825;  -0.0825 0.0875;  -0.0825 0.0925;  -0.0825 0.0975;
    -0.0825 0.1025;  -0.0825 0.1075;  -0.0825 0.1125;  -0.0825 0.1175;  -0.0825 0.1225;  -0.0825 0.1275;  -0.0825 0.1325;  -0.0825 0.1375;
    -0.0775 0.0825;  -0.0775 0.0875;  -0.0775 0.0925;  -0.0775 0.0975;  -0.0775 0.1025;  -0.0775 0.1075;  -0.0775 0.1125;  -0.0775 0.1175;
    -0.0775 0.1225;  -0.0775 0.1275;  -0.0775 0.1325;  -0.0775 0.1375;  -0.0725 0.0825;  -0.0725 0.0875;  -0.0725 0.0925;  -0.0725 0.0975;
    -0.0725 0.1025;  -0.0725 0.1075;  -0.0725 0.1125;  -0.0725 0.1175;  -0.0725 0.1225;  -0.0725 0.1275;  -0.0725 0.1325;  -0.0725 0.1375;
    -0.0725 0.1425;  -0.0675 0.0775;  -0.0675 0.0825;  -0.0675 0.0875;  -0.0675 0.0925;  -0.0675 0.0975;  -0.0675 0.1025;  -0.0675 0.1075;
    -0.0675 0.1125;  -0.0675 0.1175;  -0.0675 0.1225;  -0.0675 0.1275;  -0.0675 0.1325;  -0.0675 0.1375;  -0.0675 0.1425;  -0.0625 0.0775;
    -0.0625 0.0825;  -0.0625 0.0875;  -0.0625 0.0925;  -0.0625 0.0975;  -0.0625 0.1025;  -0.0625 0.1075;  -0.0625 0.1125;  -0.0625 0.1175;
    -0.0625 0.1225;  -0.0625 0.1275;  -0.0625 0.1325;  -0.0625 0.1375;  -0.0625 0.1425;  -0.0575 0.0725;  -0.0575 0.0775;  -0.0575 0.0825;
    -0.0575 0.0875;  -0.0575 0.0925;  -0.0575 0.0975;  -0.0575 0.1025;  -0.0575 0.1075;  -0.0575 0.1125;  -0.0575 0.1175;  -0.0575 0.1225;
    -0.0575 0.1275;  -0.0575 0.1325;  -0.0575 0.1375;  -0.0575 0.1425;  -0.0575 0.1475;  -0.0525 -0.0225;  -0.0525 -0.0175;  -0.0525 -0.0125;
    -0.0525 -0.0075;  -0.0525 -0.0025;  -0.0525 0.0025;  -0.0525 0.0075;  -0.0525 0.0125;  -0.0525 0.0175;  -0.0525 0.0225;  -0.0525 0.0725;
    -0.0525 0.0775;  -0.0525 0.0825;  -0.0525 0.0875;  -0.0525 0.0925;  -0.0525 0.0975;  -0.0525 0.1025;  -0.0525 0.1075;  -0.0525 0.1125;
    -0.0525 0.1175;  -0.0525 0.1225;  -0.0525 0.1275;  -0.0525 0.1325;  -0.0525 0.1375;  -0.0525 0.1425;  -0.0525 0.1475;  -0.0475 -0.0325;
    -0.0475 -0.0275;  -0.0475 -0.0225;  -0.0475 -0.0175;  -0.0475 -0.0125;  -0.0475 -0.0075;  -0.0475 -0.0025;  -0.0475 0.0025;  -0.0475 0.0075;
    -0.0475 0.0125;  -0.0475 0.0175;  -0.0475 0.0225;  -0.0475 0.0275;  -0.0475 0.0325;  -0.0475 0.0675;  -0.0475 0.0725;  -0.0475 0.0775;
    -0.0475 0.0825;  -0.0475 0.0875;  -0.0475 0.0925;  -0.0475 0.0975;  -0.0475 0.1025;  -0.0475 0.1075;  -0.0475 0.1125;  -0.0475 0.1175;
    -0.0475 0.1225;  -0.0475 0.1275;  -0.0475 0.1325;  -0.0475 0.1375;  -0.0475 0.1425;  -0.0475 0.1475;  -0.0425 -0.0375;  -0.0425 -0.0325;
    -0.0425 -0.0275;  -0.0425 -0.0225;  -0.0425 -0.0175;  -0.0425 -0.0125;  -0.0425 -0.0075;  -0.0425 -0.0025;  -0.0425 0.0025;  -0.0425 0.0075;
    -0.0425 0.0125;  -0.0425 0.0175;  -0.0425 0.0225;  -0.0425 0.0275;  -0.0425 0.0325;  -0.0425 0.0375;  -0.0425 0.0625;  -0.0425 0.0675;
    -0.0425 0.0725;  -0.0425 0.0775;  -0.0425 0.0825;  -0.0425 0.0875;  -0.0425 0.0925;  -0.0425 0.0975;  -0.0425 0.1025;  -0.0425 0.1075;
    -0.0425 0.1125;  -0.0425 0.1175;  -0.0425 0.1225;  -0.0425 0.1275;  -0.0425 0.1325;  -0.0425 0.1375;  -0.0425 0.1425;  -0.0425 0.1475;
    -0.0375 -0.0425;  -0.0375 -0.0375;  -0.0375 -0.0325;  -0.0375 -0.0275;  -0.0375 -0.0225;  -0.0375 -0.0175;  -0.0375 -0.0125;  -0.0375 -0.0075;
    -0.0375 -0.0025;  -0.0375 0.0025;  -0.0375 0.0075;  -0.0375 0.0125;  -0.0375 0.0175;  -0.0375 0.0225;  -0.0375 0.0275;  -0.0375 0.0325;
    -0.0375 0.0375;  -0.0375 0.0425;  -0.0375 0.0575;  -0.0375 0.0625;  -0.0375 0.0675;  -0.0375 0.0725;  -0.0375 0.0775;  -0.0375 0.0825;
    -0.0375 0.0875;  -0.0375 0.0925;  -0.0375 0.0975;  -0.0375 0.1025;  -0.0375 0.1075;  -0.0375 0.1125;  -0.0375 0.1175;  -0.0375 0.1225;
    -0.0375 0.1275;  -0.0375 0.1325;  -0.0375 0.1375;  -0.0375 0.1425;  -0.0375 0.1475;  -0.0375 0.1525;  -0.0325 -0.0425;  -0.0325 -0.0375;
    -0.0325 -0.0325;  -0.0325 -0.0275;  -0.0325 -0.0225;  -0.0325 -0.0175;  -0.0325 -0.0125;  -0.0325 -0.0075;  -0.0325 -0.0025;  -0.0325 0.0025;
    -0.0325 0.0075;  -0.0325 0.0125;  -0.0325 0.0175;  -0.0325 0.0225;  -0.0325 0.0275;  -0.0325 0.0325;  -0.0325 0.0375;  -0.0325 0.0425;
    -0.0325 0.0475;  -0.0325 0.0525;  -0.0325 0.0575;  -0.0325 0.0625;  -0.0325 0.0675;  -0.0325 0.0725;  -0.0325 0.0775;  -0.0325 0.0825;
    -0.0325 0.0875;  -0.0325 0.0925;  -0.0325 0.0975;  -0.0325 0.1025;  -0.0325 0.1075;  -0.0325 0.1125;  -0.0325 0.1175;  -0.0325 0.1225;
    -0.0325 0.1275;  -0.0325 0.1325;  -0.0325 0.1375;  -0.0325 0.1425;  -0.0325 0.1475;  -0.0325 0.1525;  -0.0275 -0.0475;  -0.0275 -0.0425;
    -0.0275 -0.0375;  -0.0275 -0.0325;  -0.0275 -0.0275;  -0.0275 -0.0225;  -0.0275 -0.0175;  -0.0275 -0.0125;  -0.0275 -0.0075;  -0.0275 -0.0025;
    -0.0275 0.0025;  -0.0275 0.0075;  -0.0275 0.0125;  -0.0275 0.0175;  -0.0275 0.0225;  -0.0275 0.0275;  -0.0275 0.0325;  -0.0275 0.0375;
    -0.0275 0.0425;  -0.0275 0.0475;  -0.0275 0.0525;  -0.0275 0.0575;  -0.0275 0.0625;  -0.0275 0.0675;  -0.0275 0.0725;  -0.0275 0.0775;
    -0.0275 0.0825;  -0.0275 0.0875;  -0.0275 0.0925;  -0.0275 0.0975;  -0.0275 0.1025;  -0.0275 0.1075;  -0.0275 0.1125;  -0.0275 0.1175;
    -0.0275 0.1225;  -0.0275 0.1275;  -0.0275 0.1325;  -0.0275 0.1375;  -0.0275 0.1425;  -0.0275 0.1475;  -0.0275 0.1525;  -0.0225 -0.0475;
    -0.0225 -0.0425;  -0.0225 -0.0375;  -0.0225 -0.0325;  -0.0225 -0.0275;  -0.0225 -0.0225;  -0.0225 -0.0175;  -0.0225 -0.0125;  -0.0225 -0.0075;
    -0.0225 -0.0025;  -0.0225 0.0025;  -0.0225 0.0075;  -0.0225 0.0125;  -0.0225 0.0175;  -0.0225 0.0225;  -0.0225 0.0275;  -0.0225 0.0325;
    -0.0225 0.0375;  -0.0225 0.0425;  -0.0225 0.0475;  -0.0225 0.0525;  -0.0225 0.0575;  -0.0225 0.0625;  -0.0225 0.0675;  -0.0225 0.0725;
    -0.0225 0.0775;  -0.0225 0.0825;  -0.0225 0.0875;  -0.0225 0.0925;  -0.0225 0.0975;  -0.0225 0.1025;  -0.0225 0.1075;  -0.0225 0.1125;
    -0.0225 0.1175;  -0.0225 0.1225;  -0.0225 0.1275;  -0.0225 0.1325;  -0.0225 0.1375;  -0.0225 0.1425;  -0.0225 0.1475;  -0.0225 0.1525;
    -0.0225 0.1575;  -0.0175 -0.0525;  -0.0175 -0.0475;  -0.0175 -0.0425;  -0.0175 -0.0375;  -0.0175 -0.0325;  -0.0175 -0.0275;  -0.0175 -0.0225;
    -0.0175 -0.0175;  -0.0175 -0.0125;  -0.0175 -0.0075;  -0.0175 -0.0025;  -0.0175 0.0025;  -0.0175 0.0075;  -0.0175 0.0125;  -0.0175 0.0175;
    -0.0175 0.0225;  -0.0175 0.0275;  -0.0175 0.0325;  -0.0175 0.0375;  -0.0175 0.0425;  -0.0175 0.0475;  -0.0175 0.0525;  -0.0175 0.0575;
    -0.0175 0.0625;  -0.0175 0.0675;  -0.0175 0.0725;  -0.0175 0.0775;  -0.0175 0.0825;  -0.0175 0.0875;  -0.0175 0.0925;  -0.0175 0.0975;
    -0.0175 0.1025;  -0.0175 0.1075;  -0.0175 0.1125;  -0.0175 0.1175;  -0.0175 0.1225;  -0.0175 0.1275;  -0.0175 0.1325;  -0.0175 0.1375;
    -0.0175 0.1425;  -0.0175 0.1475;  -0.0175 0.1525;  -0.0175 0.1575;  -0.0125 -0.0525;  -0.0125 -0.0475;  -0.0125 -0.0425;  -0.0125 -0.0375;
    -0.0125 -0.0325;  -0.0125 -0.0275;  -0.0125 -0.0225;  -0.0125 -0.0175;  -0.0125 -0.0125;  -0.0125 -0.0075;  -0.0125 -0.0025;  -0.0125 0.0025;
    -0.0125 0.0075;  -0.0125 0.0125;  -0.0125 0.0175;  -0.0125 0.0225;  -0.0125 0.0275;  -0.0125 0.0325;  -0.0125 0.0375;  -0.0125 0.0425;
    -0.0125 0.0475;  -0.0125 0.0525;  -0.0125 0.0575;  -0.0125 0.0625;  -0.0125 0.0675;  -0.0125 0.0725;  -0.0125 0.0775;  -0.0125 0.0825;
    -0.0125 0.0875;  -0.0125 0.0925;  -0.0125 0.0975;  -0.0125 0.1025;  -0.0125 0.1075;  -0.0125 0.1125;  -0.0125 0.1175;  -0.0125 0.1225;
    -0.0125 0.1275;  -0.0125 0.1325;  -0.0125 0.1375;  -0.0125 0.1425;  -0.0125 0.1475;  -0.0125 0.1525;  -0.0125 0.1575;  -0.0075 -0.0525;
    -0.0075 -0.0475;  -0.0075 -0.0425;  -0.0075 -0.0375;  -0.0075 -0.0325;  -0.0075 -0.0275;  -0.0075 -0.0225;  -0.0075 -0.0175;  -0.0075 -0.0125;
    -0.0075 -0.0075;  -0.0075 -0.0025;  -0.0075 0.0025;  -0.0075 0.0075;  -0.0075 0.0125;  -0.0075 0.0175;  -0.0075 0.0225;  -0.0075 0.0275;
    -0.0075 0.0325;  -0.0075 0.0375;  -0.0075 0.0425;  -0.0075 0.0475;  -0.0075 0.0525;  -0.0075 0.0575;  -0.0075 0.0625;  -0.0075 0.0675;
    -0.0075 0.0725;  -0.0075 0.0775;  -0.0075 0.0825;  -0.0075 0.0875;  -0.0075 0.0925;  -0.0075 0.0975;  -0.0075 0.1025;  -0.0075 0.1075;
    -0.0075 0.1125;  -0.0075 0.1175;  -0.0075 0.1225;  -0.0075 0.1275;  -0.0075 0.1325;  -0.0075 0.1375;  -0.0075 0.1425;  -0.0075 0.1475;
    -0.0075 0.1525;  -0.0075 0.1575;  -0.0075 0.1625;  -0.0025 -0.0525;  -0.0025 -0.0475;  -0.0025 -0.0425;  -0.0025 -0.0375;  -0.0025 -0.0325;
    -0.0025 -0.0275;  -0.0025 -0.0225;  -0.0025 -0.0175;  -0.0025 -0.0125;  -0.0025 -0.0075;  -0.0025 -0.0025;  -0.0025 0.0025;  -0.0025 0.0075;
    -0.0025 0.0125;  -0.0025 0.0175;  -0.0025 0.0225;  -0.0025 0.0275;  -0.0025 0.0325;  -0.0025 0.0375;  -0.0025 0.0425;  -0.0025 0.0475;
    -0.0025 0.0525;  -0.0025 0.0575;  -0.0025 0.0625;  -0.0025 0.0675;  -0.0025 0.0725;  -0.0025 0.0775;  -0.0025 0.0825;  -0.0025 0.0875;
    -0.0025 0.0925;  -0.0025 0.0975;  -0.0025 0.1025;  -0.0025 0.1075;  -0.0025 0.1125;  -0.0025 0.1175;  -0.0025 0.1225;  -0.0025 0.1275;
    -0.0025 0.1325;  -0.0025 0.1375;  -0.0025 0.1425;  -0.0025 0.1475;  -0.0025 0.1525;  -0.0025 0.1575;  -0.0025 0.1625;  0.0025 -0.0525;
    0.0025 -0.0475;  0.0025 -0.0425;  0.0025 -0.0375;  0.0025 -0.0325;  0.0025 -0.0275;  0.0025 -0.0225;  0.0025 -0.0175;  0.0025 -0.0125;
    0.0025 -0.0075;  0.0025 -0.0025;  0.0025 0.0025;  0.0025 0.0075;  0.0025 0.0125;  0.0025 0.0175;  0.0025 0.0225;  0.0025 0.0275;
    0.0025 0.0325;  0.0025 0.0375;  0.0025 0.0425;  0.0025 0.0475;  0.0025 0.0525;  0.0025 0.0575;  0.0025 0.0625;  0.0025 0.0675;
    0.0025 0.0725;  0.0025 0.0775;  0.0025 0.0825;  0.0025 0.0875;  0.0025 0.0925;  0.0025 0.0975;  0.0025 0.1025;  0.0025 0.1075;
    0.0025 0.1125;  0.0025 0.1175;  0.0025 0.1225;  0.0025 0.1275;  0.0025 0.1325;  0.0025 0.1375;  0.0025 0.1425;  0.0025 0.1475;
    0.0025 0.1525;  0.0025 0.1575;  0.0025 0.1625;  0.0075 -0.0525;  0.0075 -0.0475;  0.0075 -0.0425;  0.0075 -0.0375;  0.0075 -0.0325;
    0.0075 -0.0275;  0.0075 -0.0225;  0.0075 -0.0175;  0.0075 -0.0125;  0.0075 -0.0075;  0.0075 -0.0025;  0.0075 0.0025;  0.0075 0.0075;
    0.0075 0.0125;  0.0075 0.0175;  0.0075 0.0225;  0.0075 0.0275;  0.0075 0.0325;  0.0075 0.0375;  0.0075 0.0425;  0.0075 0.0475;
    0.0075 0.0525;  0.0075 0.0575;  0.0075 0.0625;  0.0075 0.0675;  0.0075 0.0725;  0.0075 0.0775;  0.0075 0.0825;  0.0075 0.0875;
    0.0075 0.0925;  0.0075 0.0975;  0.0075 0.1025;  0.0075 0.1075;  0.0075 0.1125;  0.0075 0.1175;  0.0075 0.1225;  0.0075 0.1275;
    0.0075 0.1325;  0.0075 0.1375;  0.0075 0.1425;  0.0075 0.1475;  0.0075 0.1525;  0.0125 -0.0525;  0.0125 -0.0475;  0.0125 -0.0425;
    0.0125 -0.0375;  0.0125 -0.0325;  0.0125 -0.0275;  0.0125 -0.0225;  0.0125 -0.0175;  0.0125 -0.0125;  0.0125 -0.0075;  0.0125 -0.0025;
    0.0125 0.0025;  0.0125 0.0075;  0.0125 0.0125;  0.0125 0.0175;  0.0125 0.0225;  0.0125 0.0275;  0.0125 0.0325;  0.0125 0.0375;
    0.0125 0.0425;  0.0125 0.0475;  0.0125 0.0525;  0.0125 0.0575;  0.0125 0.0625;  0.0125 0.0675;  0.0125 0.0725;  0.0125 0.0775;
    0.0125 0.0825;  0.0125 0.0875;  0.0125 0.0925;  0.0125 0.0975;  0.0125 0.1025;  0.0125 0.1075;  0.0125 0.1125;  0.0125 0.1175;
    0.0125 0.1225;  0.0125 0.1275;  0.0125 0.1325;  0.0125 0.1375;  0.0125 0.1425;  0.0175 -0.0525;  0.0175 -0.0475;  0.0175 -0.0425;
    0.0175 -0.0375;  0.0175 -0.0325;  0.0175 -0.0275;  0.0175 -0.0225;  0.0175 -0.0175;  0.0175 -0.0125;  0.0175 -0.0075;  0.0175 -0.0025;
    0.0175 0.0025;  0.0175 0.0075;  0.0175 0.0125;  0.0175 0.0175;  0.0175 0.0225;  0.0175 0.0275;  0.0175 0.0325;  0.0175 0.0375;
    0.0175 0.0425;  0.0175 0.0475;  0.0175 0.0525;  0.0175 0.0575;  0.0175 0.0625;  0.0175 0.0675;  0.0175 0.0725;  0.0175 0.0775;
    0.0175 0.0825;  0.0175 0.0875;  0.0175 0.0925;  0.0175 0.0975;  0.0175 0.1025;  0.0175 0.1075;  0.0175 0.1125;  0.0175 0.1175;
    0.0175 0.1225;  0.0175 0.1275;  0.0175 0.1325;  0.0225 -0.0525;  0.0225 -0.0475;  0.0225 -0.0425;  0.0225 -0.0375;  0.0225 -0.0325;
    0.0225 -0.0275;  0.0225 -0.0225;  0.0225 -0.0175;  0.0225 -0.0125;  0.0225 -0.0075;  0.0225 -0.0025;  0.0225 0.0025;  0.0225 0.0075;
    0.0225 0.0125;  0.0225 0.0175;  0.0225 0.0225;  0.0225 0.0275;  0.0225 0.0325;  0.0225 0.0375;  0.0225 0.0425;  0.0225 0.0475;
    0.0225 0.0525;  0.0225 0.0575;  0.0225 0.0625;  0.0225 0.0675;  0.0225 0.0725;  0.0225 0.0775;  0.0225 0.0825;  0.0225 0.0875;
    0.0225 0.0925;  0.0225 0.0975;  0.0225 0.1025;  0.0225 0.1075;  0.0225 0.1125;  0.0225 0.1175;  0.0225 0.1225;  0.0225 0.1275;
    0.0275 -0.0475;  0.0275 -0.0425;  0.0275 -0.0375;  0.0275 -0.0325;  0.0275 -0.0275;  0.0275 -0.0225;  0.0275 -0.0175;  0.0275 -0.0125;
    0.0275 -0.0075;  0.0275 -0.0025;  0.0275 0.0025;  0.0275 0.0075;  0.0275 0.0125;  0.0275 0.0175;  0.0275 0.0225;  0.0275 0.0275;
    0.0275 0.0325;  0.0275 0.0375;  0.0275 0.0425;  0.0275 0.0475;  0.0275 0.0525;  0.0275 0.0575;  0.0275 0.0625;  0.0275 0.0675;
    0.0275 0.0725;  0.0275 0.0775;  0.0275 0.0825;  0.0275 0.0875;  0.0275 0.0925;  0.0275 0.0975;  0.0275 0.1025;  0.0275 0.1075;
    0.0275 0.1125;  0.0275 0.1175;  0.0325 -0.0475;  0.0325 -0.0425;  0.0325 -0.0375;  0.0325 -0.0325;  0.0325 -0.0275;  0.0325 -0.0225;
    0.0325 -0.0175;  0.0325 -0.0125;  0.0325 -0.0075;  0.0325 -0.0025;  0.0325 0.0025;  0.0325 0.0075;  0.0325 0.0125;  0.0325 0.0175;
    0.0325 0.0225;  0.0325 0.0275;  0.0325 0.0325;  0.0325 0.0375;  0.0325 0.0425;  0.0325 0.0475;  0.0325 0.0525;  0.0325 0.0575;
    0.0325 0.0625;  0.0325 0.0675;  0.0325 0.0725;  0.0325 0.0775;  0.0325 0.0825;  0.0325 0.0875;  0.0325 0.0925;  0.0325 0.0975;
    0.0325 0.1025;  0.0325 0.1075;  0.0325 0.1125;  0.0375 -0.0425;  0.0375 -0.0375;  0.0375 -0.0325;  0.0375 -0.0275;  0.0375 -0.0225;
    0.0375 -0.0175;  0.0375 -0.0125;  0.0375 -0.0075;  0.0375 -0.0025;  0.0375 0.0025;  0.0375 0.0075;  0.0375 0.0125;  0.0375 0.0175;
    0.0375 0.0225;  0.0375 0.0275;  0.0375 0.0325;  0.0375 0.0375;  0.0375 0.0425;  0.0375 0.0475;  0.0375 0.0525;  0.0375 0.0575;
    0.0375 0.0625;  0.0375 0.0675;  0.0375 0.0725;  0.0375 0.0775;  0.0375 0.0825;  0.0375 0.0875;  0.0375 0.0925;  0.0375 0.0975;
    0.0375 0.1025;  0.0375 0.1075;  0.0425 -0.0375;  0.0425 -0.0325;  0.0425 -0.0275;  0.0425 -0.0225;  0.0425 -0.0175;  0.0425 -0.0125;
    0.0425 -0.0075;  0.0425 -0.0025;  0.0425 0.0025;  0.0425 0.0075;  0.0425 0.0125;  0.0425 0.0175;  0.0425 0.0225;  0.0425 0.0275;
    0.0425 0.0325;  0.0425 0.0375;  0.0425 0.0425;  0.0425 0.0475;  0.0425 0.0525;  0.0425 0.0575;  0.0425 0.0625;  0.0425 0.0675;
    0.0425 0.0725;  0.0425 0.0775;  0.0425 0.0825;  0.0425 0.0875;  0.0425 0.0925;  0.0425 0.0975;  0.0425 0.1025;  0.0425 0.1075;
    0.0475 -0.0325;  0.0475 -0.0275;  0.0475 -0.0225;  0.0475 -0.0175;  0.0475 -0.0125;  0.0475 -0.0075;  0.0475 -0.0025;  0.0475 0.0025;
    0.0475 0.0075;  0.0475 0.0125;  0.0475 0.0175;  0.0475 0.0225;  0.0475 0.0275;  0.0475 0.0325;  0.0475 0.0375;  0.0475 0.0425;
    0.0475 0.0475;  0.0475 0.0525;  0.0475 0.0575;  0.0475 0.0625;  0.0475 0.0675;  0.0475 0.0725;  0.0475 0.0775;  0.0475 0.0825;
    0.0475 0.0875;  0.0475 0.0925;  0.0475 0.0975;  0.0475 0.1025;  0.0525 -0.0225;  0.0525 -0.0175;  0.0525 -0.0125;  0.0525 -0.0075;
    0.0525 -0.0025;  0.0525 0.0025;  0.0525 0.0075;  0.0525 0.0125;  0.0525 0.0175;  0.0525 0.0225;  0.0525 0.0275;  0.0525 0.0325;
    0.0525 0.0375;  0.0525 0.0425;  0.0525 0.0475;  0.0525 0.0525;  0.0525 0.0575;  0.0525 0.0625;  0.0525 0.0675;  0.0525 0.0725;
    0.0525 0.0775;  0.0525 0.0825;  0.0525 0.0875;  0.0525 0.0925;  0.0525 0.0975;  0.0575 0.0175;  0.0575 0.0225;  0.0575 0.0275;
    0.0575 0.0325;  0.0575 0.0375;  0.0575 0.0425;  0.0575 0.0475;  0.0575 0.0525;  0.0575 0.0575;  0.0575 0.0625;  0.0575 0.0675;
    0.0575 0.0725;  0.0575 0.0775;  0.0575 0.0825;  0.0575 0.0875;  0.0575 0.0925;  0.0575 0.0975;  0.0625 0.0275;  0.0625 0.0325;
    0.0625 0.0375;  0.0625 0.0425;  0.0625 0.0475;  0.0625 0.0525;  0.0625 0.0575;  0.0625 0.0625;  0.0625 0.0675;  0.0625 0.0725;
    0.0625 0.0775;  0.0625 0.0825;  0.0625 0.0875;  0.0625 0.0925;  0.0675 0.0375;  0.0675 0.0425;  0.0675 0.0475;  0.0675 0.0525;
    0.0675 0.0575;  0.0675 0.0625;  0.0675 0.0675;  0.0675 0.0725;  0.0675 0.0775;  0.0675 0.0825;  0.0675 0.0875;  0.0675 0.0925;
    0.0725 0.0525;  0.0725 0.0575;  0.0725 0.0625;  0.0725 0.0675;  0.0725 0.0725;  0.0725 0.0775;  0.0725 0.0825;  0.0725 0.0875;
    0.0725 0.0925;  0.0775 0.0625;  0.0775 0.0675;  0.0775 0.0725;  0.0775 0.0775;  0.0775 0.0825;  0.0775 0.0875; ];
S4 = [ ...
    -0.0475 -0.0075;  -0.0475 -0.0025;  -0.0475 0.0025;  -0.0475 0.0075;  -0.0425 -0.0175;  -0.0425 -0.0125;  -0.0425 -0.0075;  -0.0425 -0.0025;
    -0.0425 0.0025;  -0.0425 0.0075;  -0.0425 0.0125;  -0.0425 0.0175;  -0.0375 -0.0275;  -0.0375 -0.0225;  -0.0375 -0.0175;  -0.0375 -0.0125;
    -0.0375 -0.0075;  -0.0375 -0.0025;  -0.0375 0.0025;  -0.0375 0.0075;  -0.0375 0.0125;  -0.0375 0.0175;  -0.0375 0.0225;  -0.0375 0.0275;
    -0.0325 -0.0325;  -0.0325 -0.0275;  -0.0325 -0.0225;  -0.0325 -0.0175;  -0.0325 -0.0125;  -0.0325 -0.0075;  -0.0325 -0.0025;  -0.0325 0.0025;
    -0.0325 0.0075;  -0.0325 0.0125;  -0.0325 0.0175;  -0.0325 0.0225;  -0.0325 0.0275;  -0.0325 0.0325;  -0.0275 -0.0375;  -0.0275 -0.0325;
    -0.0275 -0.0275;  -0.0275 -0.0225;  -0.0275 -0.0175;  -0.0275 -0.0125;  -0.0275 -0.0075;  -0.0275 -0.0025;  -0.0275 0.0025;  -0.0275 0.0075;
    -0.0275 0.0125;  -0.0275 0.0175;  -0.0275 0.0225;  -0.0275 0.0275;  -0.0275 0.0325;  -0.0275 0.0375;  -0.0225 -0.0425;  -0.0225 -0.0375;
    -0.0225 -0.0325;  -0.0225 -0.0275;  -0.0225 -0.0225;  -0.0225 -0.0175;  -0.0225 -0.0125;  -0.0225 -0.0075;  -0.0225 -0.0025;  -0.0225 0.0025;
    -0.0225 0.0075;  -0.0225 0.0125;  -0.0225 0.0175;  -0.0225 0.0225;  -0.0225 0.0275;  -0.0225 0.0325;  -0.0225 0.0375;  -0.0225 0.0425;
    -0.0175 -0.0425;  -0.0175 -0.0375;  -0.0175 -0.0325;  -0.0175 -0.0275;  -0.0175 -0.0225;  -0.0175 -0.0175;  -0.0175 -0.0125;  -0.0175 -0.0075;
    -0.0175 -0.0025;  -0.0175 0.0025;  -0.0175 0.0075;  -0.0175 0.0125;  -0.0175 0.0175;  -0.0175 0.0225;  -0.0175 0.0275;  -0.0175 0.0325;
    -0.0175 0.0375;  -0.0175 0.0425;  -0.0125 -0.0425;  -0.0125 -0.0375;  -0.0125 -0.0325;  -0.0125 -0.0275;  -0.0125 -0.0225;  -0.0125 -0.0175;
    -0.0125 -0.0125;  -0.0125 -0.0075;  -0.0125 -0.0025;  -0.0125 0.0025;  -0.0125 0.0075;  -0.0125 0.0125;  -0.0125 0.0175;  -0.0125 0.0225;
    -0.0125 0.0275;  -0.0125 0.0325;  -0.0125 0.0375;  -0.0125 0.0425;  -0.0075 -0.0425;  -0.0075 -0.0375;  -0.0075 -0.0325;  -0.0075 -0.0275;
    -0.0075 -0.0225;  -0.0075 -0.0175;  -0.0075 -0.0125;  -0.0075 -0.0075;  -0.0075 -0.0025;  -0.0075 0.0025;  -0.0075 0.0075;  -0.0075 0.0125;
    -0.0075 0.0175;  -0.0075 0.0225;  -0.0075 0.0275;  -0.0075 0.0325;  -0.0075 0.0375;  -0.0075 0.0425;  -0.0025 -0.0425;  -0.0025 -0.0375;
    -0.0025 -0.0325;  -0.0025 -0.0275;  -0.0025 -0.0225;  -0.0025 -0.0175;  -0.0025 -0.0125;  -0.0025 -0.0075;  -0.0025 -0.0025;  -0.0025 0.0025;
    -0.0025 0.0075;  -0.0025 0.0125;  -0.0025 0.0175;  -0.0025 0.0225;  -0.0025 0.0275;  -0.0025 0.0325;  -0.0025 0.0375;  -0.0025 0.0425;
    0.0025 -0.0425;  0.0025 -0.0375;  0.0025 -0.0325;  0.0025 -0.0275;  0.0025 -0.0225;  0.0025 -0.0175;  0.0025 -0.0125;  0.0025 -0.0075;
    0.0025 -0.0025;  0.0025 0.0025;  0.0025 0.0075;  0.0025 0.0125;  0.0025 0.0175;  0.0025 0.0225;  0.0025 0.0275;  0.0025 0.0325;
    0.0025 0.0375;  0.0025 0.0425;  0.0075 -0.0425;  0.0075 -0.0375;  0.0075 -0.0325;  0.0075 -0.0275;  0.0075 -0.0225;  0.0075 -0.0175;
    0.0075 -0.0125;  0.0075 -0.0075;  0.0075 -0.0025;  0.0075 0.0025;  0.0075 0.0075;  0.0075 0.0125;  0.0075 0.0175;  0.0075 0.0225;
    0.0075 0.0275;  0.0075 0.0325;  0.0075 0.0375;  0.0075 0.0425;  0.0125 -0.0425;  0.0125 -0.0375;  0.0125 -0.0325;  0.0125 -0.0275;
    0.0125 -0.0225;  0.0125 -0.0175;  0.0125 -0.0125;  0.0125 -0.0075;  0.0125 -0.0025;  0.0125 0.0025;  0.0125 0.0075;  0.0125 0.0125;
    0.0125 0.0175;  0.0125 0.0225;  0.0125 0.0275;  0.0125 0.0325;  0.0125 0.0375;  0.0125 0.0425;  0.0175 -0.0425;  0.0175 -0.0375;
    0.0175 -0.0325;  0.0175 -0.0275;  0.0175 -0.0225;  0.0175 -0.0175;  0.0175 -0.0125;  0.0175 -0.0075;  0.0175 -0.0025;  0.0175 0.0025;
    0.0175 0.0075;  0.0175 0.0125;  0.0175 0.0175;  0.0175 0.0225;  0.0175 0.0275;  0.0175 0.0325;  0.0175 0.0375;  0.0175 0.0425;
    0.0225 -0.0425;  0.0225 -0.0375;  0.0225 -0.0325;  0.0225 -0.0275;  0.0225 -0.0225;  0.0225 -0.0175;  0.0225 -0.0125;  0.0225 -0.0075;
    0.0225 -0.0025;  0.0225 0.0025;  0.0225 0.0075;  0.0225 0.0125;  0.0225 0.0175;  0.0225 0.0225;  0.0225 0.0275;  0.0225 0.0325;
    0.0225 0.0375;  0.0225 0.0425;  0.0275 -0.0375;  0.0275 -0.0325;  0.0275 -0.0275;  0.0275 -0.0225;  0.0275 -0.0175;  0.0275 -0.0125;
    0.0275 -0.0075;  0.0275 -0.0025;  0.0275 0.0025;  0.0275 0.0075;  0.0275 0.0125;  0.0275 0.0175;  0.0275 0.0225;  0.0275 0.0275;
    0.0275 0.0325;  0.0275 0.0375;  0.0325 -0.0325;  0.0325 -0.0275;  0.0325 -0.0225;  0.0325 -0.0175;  0.0325 -0.0125;  0.0325 -0.0075;
    0.0325 -0.0025;  0.0325 0.0025;  0.0325 0.0075;  0.0325 0.0125;  0.0325 0.0175;  0.0325 0.0225;  0.0325 0.0275;  0.0325 0.0325;
    0.0375 -0.0275;  0.0375 -0.0225;  0.0375 -0.0175;  0.0375 -0.0125;  0.0375 -0.0075;  0.0375 -0.0025;  0.0375 0.0025;  0.0375 0.0075;
    0.0375 0.0125;  0.0375 0.0175;  0.0375 0.0225;  0.0375 0.0275;  0.0425 -0.0275;  0.0425 -0.0225;  0.0425 -0.0175;  0.0425 -0.0125;
    0.0425 -0.0075;  0.0425 -0.0025;  0.0425 0.0025;  0.0425 0.0075;  0.0425 0.0125;  0.0425 0.0175;  0.0425 0.0225;  0.0425 0.0275;
    0.0475 -0.0275;  0.0475 -0.0225;  0.0475 -0.0175;  0.0475 -0.0125;  0.0475 -0.0075;  0.0475 -0.0025;  0.0475 0.0025;  0.0475 0.0075;
    0.0475 0.0125;  0.0475 0.0175;  0.0475 0.0225;  0.0475 0.0275;  0.0525 -0.0275;  0.0525 -0.0225;  0.0525 -0.0175;  0.0525 -0.0125;
    0.0525 -0.0075;  0.0525 -0.0025;  0.0525 0.0025;  0.0525 0.0075;  0.0525 0.0125;  0.0525 0.0175;  0.0525 0.0225;  0.0525 0.0275;
    0.0575 -0.0275;  0.0575 -0.0225;  0.0575 -0.0175;  0.0575 -0.0125;  0.0575 -0.0075;  0.0575 -0.0025;  0.0575 0.0025;  0.0575 0.0075;
    0.0575 0.0125;  0.0575 0.0175;  0.0575 0.0225;  0.0575 0.0275;  0.0625 -0.0275;  0.0625 -0.0225;  0.0625 -0.0175;  0.0625 -0.0125;
    0.0625 -0.0075;  0.0625 -0.0025;  0.0625 0.0025;  0.0625 0.0075;  0.0625 0.0125;  0.0625 0.0175;  0.0625 0.0225;  0.0625 0.0275;
    0.0675 -0.0275;  0.0675 -0.0225;  0.0675 -0.0175;  0.0675 -0.0125;  0.0675 -0.0075;  0.0675 -0.0025;  0.0675 0.0025;  0.0675 0.0075;
    0.0675 0.0125;  0.0675 0.0175;  0.0675 0.0225;  0.0675 0.0275;  0.0725 -0.0275;  0.0725 -0.0225;  0.0725 -0.0175;  0.0725 -0.0125;
    0.0725 -0.0075;  0.0725 -0.0025;  0.0725 0.0025;  0.0725 0.0075;  0.0725 0.0125;  0.0725 0.0175;  0.0725 0.0225;  0.0725 0.0275;
    0.0775 -0.0275;  0.0775 -0.0225;  0.0775 -0.0175;  0.0775 -0.0125;  0.0775 -0.0075;  0.0775 -0.0025;  0.0775 0.0025;  0.0775 0.0075;
    0.0775 0.0125;  0.0775 0.0175;  0.0775 0.0225;  0.0775 0.0275;  0.0825 -0.0275;  0.0825 -0.0225;  0.0825 -0.0175;  0.0825 -0.0125;
    0.0825 -0.0075;  0.0825 -0.0025;  0.0825 0.0025;  0.0825 0.0075;  0.0825 0.0125;  0.0825 0.0175;  0.0825 0.0225;  0.0825 0.0275;
    0.0875 -0.0175;  0.0875 -0.0125;  0.0875 -0.0075;  0.0875 -0.0025;  0.0875 0.0025;  0.0875 0.0075;  0.0875 0.0125;  0.0875 0.0175;
    0.0925 -0.0175;  0.0925 -0.0125;  0.0925 -0.0075;  0.0925 -0.0025;  0.0925 0.0025;  0.0925 0.0075;  0.0925 0.0125;  0.0925 0.0175;
    0.0975 -0.0175;  0.0975 -0.0125;  0.0975 -0.0075;  0.0975 -0.0025;  0.0975 0.0025;  0.0975 0.0075;  0.0975 0.0125;  0.0975 0.0175;
    0.1025 -0.0175;  0.1025 -0.0125;  0.1025 -0.0075;  0.1025 -0.0025;  0.1025 0.0025;  0.1025 0.0075;  0.1025 0.0125;  0.1025 0.0175;
    0.1075 -0.0175;  0.1075 -0.0125;  0.1075 -0.0075;  0.1075 -0.0025;  0.1075 0.0025;  0.1075 0.0075;  0.1075 0.0125;  0.1075 0.0175;
    0.1125 -0.0175;  0.1125 -0.0125;  0.1125 -0.0075;  0.1125 -0.0025;  0.1125 0.0025;  0.1125 0.0075;  0.1125 0.0125;  0.1125 0.0175;
    0.1175 -0.0225;  0.1175 -0.0175;  0.1175 -0.0125;  0.1175 -0.0075;  0.1175 -0.0025;  0.1175 0.0025;  0.1175 0.0075;  0.1175 0.0125;
    0.1175 0.0175;  0.1175 0.0225;  0.1225 -0.0225;  0.1225 -0.0175;  0.1225 -0.0125;  0.1225 -0.0075;  0.1225 -0.0025;  0.1225 0.0025;
    0.1225 0.0075;  0.1225 0.0125;  0.1225 0.0175;  0.1225 0.0225;  0.1275 -0.0225;  0.1275 -0.0175;  0.1275 -0.0125;  0.1275 -0.0075;
    0.1275 -0.0025;  0.1275 0.0025;  0.1275 0.0075;  0.1275 0.0125;  0.1275 0.0175;  0.1325 -0.0225;  0.1325 -0.0175;  0.1325 -0.0125;
    0.1325 -0.0075;  0.1325 -0.0025;  0.1325 0.0025;  0.1325 0.0075;  0.1325 0.0125;  0.1325 0.0175;  0.1375 -0.0275;  0.1375 -0.0225;
    0.1375 -0.0175;  0.1375 -0.0125;  0.1375 -0.0075;  0.1375 -0.0025;  0.1375 0.0025;  0.1375 0.0075;  0.1375 0.0125;  0.1375 0.0175;
    0.1425 -0.0675;  0.1425 -0.0625;  0.1425 -0.0575;  0.1425 -0.0525;  0.1425 -0.0475;  0.1425 -0.0425;  0.1425 -0.0375;  0.1425 -0.0325;
    0.1425 -0.0275;  0.1425 -0.0225;  0.1425 -0.0175;  0.1425 -0.0125;  0.1425 -0.0075;  0.1425 -0.0025;  0.1425 0.0025;  0.1425 0.0075;
    0.1425 0.0125;  0.1425 0.0175;  0.1475 -0.0675;  0.1475 -0.0625;  0.1475 -0.0575;  0.1475 -0.0525;  0.1475 -0.0475;  0.1475 -0.0425;
    0.1475 -0.0375;  0.1475 -0.0325;  0.1475 -0.0275;  0.1475 -0.0225;  0.1475 -0.0175;  0.1475 -0.0125;  0.1475 -0.0075;  0.1475 -0.0025;
    0.1475 0.0025;  0.1475 0.0075;  0.1475 0.0125;  0.1475 0.0175;  0.1525 -0.0675;  0.1525 -0.0625;  0.1525 -0.0575;  0.1525 -0.0525;
    0.1525 -0.0475;  0.1525 -0.0425;  0.1525 -0.0375;  0.1525 -0.0325;  0.1525 -0.0275;  0.1525 -0.0225;  0.1525 -0.0175;  0.1525 -0.0125;
    0.1525 -0.0075;  0.1525 -0.0025;  0.1525 0.0025;  0.1525 0.0075;  0.1525 0.0125;  0.1525 0.0175;  0.1575 -0.0675;  0.1575 -0.0625;
    0.1575 -0.0575;  0.1575 -0.0525;  0.1575 -0.0475;  0.1575 -0.0425;  0.1575 -0.0375;  0.1575 -0.0325;  0.1575 -0.0275;  0.1575 -0.0225;
    0.1575 -0.0175;  0.1575 -0.0125;  0.1575 -0.0075;  0.1575 -0.0025;  0.1575 0.0025;  0.1575 0.0075;  0.1575 0.0125;  0.1575 0.0175;
    0.1625 -0.0675;  0.1625 -0.0625;  0.1625 -0.0575;  0.1625 -0.0525;  0.1625 -0.0475;  0.1625 -0.0425;  0.1625 -0.0375;  0.1625 -0.0325;
    0.1625 -0.0275;  0.1625 -0.0225;  0.1625 -0.0175;  0.1625 -0.0125;  0.1625 -0.0075;  0.1625 -0.0025;  0.1625 0.0025;  0.1625 0.0075;
    0.1625 0.0125;  0.1625 0.0175;  0.1675 -0.0675;  0.1675 -0.0625;  0.1675 -0.0575;  0.1675 -0.0525;  0.1675 -0.0475;  0.1675 -0.0425;
    0.1675 -0.0375;  0.1675 -0.0325;  0.1675 -0.0275;  0.1675 -0.0225;  0.1675 -0.0175;  0.1675 -0.0125;  0.1675 -0.0075;  0.1675 -0.0025;
    0.1675 0.0025;  0.1675 0.0075;  0.1675 0.0125;  0.1675 0.0175;  0.1725 -0.0675;  0.1725 -0.0625;  0.1725 -0.0575;  0.1725 -0.0525;
    0.1725 -0.0475;  0.1725 -0.0425;  0.1725 -0.0375;  0.1725 -0.0325;  0.1725 -0.0275;  0.1725 -0.0225;  0.1725 -0.0175;  0.1725 -0.0125;
    0.1725 -0.0075;  0.1725 -0.0025;  0.1725 0.0025;  0.1725 0.0075;  0.1725 0.0125;  0.1725 0.0175;  0.1775 -0.0675;  0.1775 -0.0625;
    0.1775 -0.0575;  0.1775 -0.0525;  0.1775 -0.0475;  0.1775 -0.0425;  0.1775 -0.0375;  0.1775 -0.0325;  0.1775 -0.0275;  0.1775 -0.0225;
    0.1775 -0.0175;  0.1775 -0.0125;  0.1775 -0.0075;  0.1775 -0.0025;  0.1775 0.0025;  0.1775 0.0075;  0.1775 0.0125;  0.1775 0.0175;
    0.1825 -0.0675;  0.1825 -0.0625;  0.1825 -0.0575;  0.1825 -0.0525;  0.1825 -0.0475;  0.1825 -0.0425;  0.1825 -0.0375;  0.1825 -0.0325;
    0.1825 -0.0275;  0.1825 -0.0225;  0.1825 -0.0175;  0.1825 -0.0125;  0.1825 -0.0075;  0.1825 -0.0025;  0.1825 0.0025;  0.1825 0.0075;
    0.1825 0.0125;  0.1825 0.0175;  0.1875 -0.0275;  0.1875 -0.0225;  0.1875 -0.0175;  0.1875 -0.0125;  0.1875 -0.0075;  0.1875 -0.0025;
    0.1875 0.0025;  0.1875 0.0075;  0.1875 0.0125;  0.1875 0.0175;  0.1925 -0.0225;  0.1925 -0.0175;  0.1925 -0.0125;  0.1925 -0.0075;
    0.1925 -0.0025;  0.1925 0.0025;  0.1925 0.0075;  0.1925 0.0125;  0.1925 0.0175;  0.1975 -0.0225;  0.1975 -0.0175;  0.1975 -0.0125;
    0.1975 -0.0075;  0.1975 -0.0025;  0.1975 0.0025;  0.1975 0.0075;  0.1975 0.0125;  0.1975 0.0175;  0.2025 -0.0225;  0.2025 -0.0175;
    0.2025 -0.0125;  0.2025 -0.0075;  0.2025 -0.0025;  0.2025 0.0025;  0.2025 0.0075;  0.2025 0.0125;  0.2025 0.0175;  0.2075 -0.0225;
    0.2075 -0.0175;  0.2075 -0.0125;  0.2075 -0.0075;  0.2075 -0.0025;  0.2075 0.0025;  0.2075 0.0075;  0.2075 0.0125;  0.2075 0.0175;
    0.2125 -0.0125;  0.2125 -0.0075;  0.2125 -0.0025;  0.2125 0.0025;  0.2125 0.0075;  0.2125 0.0125;  0.2175 -0.0125;  0.2175 -0.0075;
    0.2175 -0.0025;  0.2175 0.0025;  0.2175 0.0075;  0.2175 0.0125;  0.2175 0.0175;  0.2225 -0.0125;  0.2225 -0.0075;  0.2225 -0.0025;
    0.2225 0.0025;  0.2225 0.0075;  0.2225 0.0125;  0.2225 0.0175;  0.2275 -0.0125;  0.2275 -0.0075;  0.2275 -0.0025;  0.2275 0.0025;
    0.2275 0.0075;  0.2275 0.0125;  0.2275 0.0175;  0.2325 -0.0125;  0.2325 -0.0075;  0.2325 -0.0025;  0.2325 0.0025;  0.2325 0.0075;
    0.2325 0.0125;  0.2325 0.0175;  0.2375 -0.0125;  0.2375 -0.0075;  0.2375 -0.0025;  0.2375 0.0025;  0.2375 0.0075;  0.2375 0.0125;
    0.2375 0.0175;  0.2425 -0.0125;  0.2425 -0.0075;  0.2425 -0.0025;  0.2425 0.0025;  0.2425 0.0075;  0.2425 0.0125;  0.2425 0.0175;
    0.2475 -0.0075;  0.2475 -0.0025;  0.2475 0.0025;  0.2475 0.0075;  0.2475 0.0125;  0.2475 0.0175;  0.2525 -0.0075;  0.2525 -0.0025;
    0.2525 0.0025;  0.2525 0.0125;  0.2525 0.0175;  0.2575 -0.0075;  0.2575 -0.0025;  0.2575 0.0025;  0.2575 0.0125;  0.2575 0.0175;
    0.2625 -0.0125;  0.2625 -0.0075;  0.2625 -0.0025;  0.2625 0.0025;  0.2625 0.0075;  0.2625 0.0125;  0.2625 0.0175;  0.2675 -0.0125;
    0.2675 -0.0075;  0.2675 -0.0025;  0.2675 0.0025;  0.2675 0.0075;  0.2675 0.0125;  0.2675 0.0175;  0.2725 -0.0125;  0.2725 -0.0075;
    0.2725 -0.0025;  0.2725 0.0025;  0.2725 0.0075;  0.2725 0.0125;  0.2725 0.0175;  0.2775 -0.0125;  0.2775 -0.0075;  0.2775 -0.0025;
    0.2775 0.0025;  0.2775 0.0075;  0.2775 0.0125;  0.2775 0.0175;  0.2825 -0.0125;  0.2825 -0.0075;  0.2825 -0.0025;  0.2825 0.0025;
    0.2825 0.0075;  0.2825 0.0125;  0.2825 0.0175;  0.2875 -0.0125;  0.2875 -0.0075;  0.2875 -0.0025;  0.2875 0.0025;  0.2875 0.0075;
    0.2875 0.0125;  0.2875 0.0175;  0.2925 -0.0125;  0.2925 -0.0075;  0.2925 -0.0025;  0.2925 0.0025;  0.2925 0.0075;  0.2925 0.0125;
    0.2925 0.0175;  0.2975 -0.0125;  0.2975 -0.0075;  0.2975 -0.0025;  0.2975 0.0025;  0.2975 0.0075;  0.2975 0.0125;  0.2975 0.0175; ];
end
