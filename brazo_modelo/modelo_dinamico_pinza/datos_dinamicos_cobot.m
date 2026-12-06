function dyn = datos_dinamicos_cobot()
% DATOS_DINAMICOS_COBOT  Masas, centros de masa e inercias de cada eslabon del cobot 4 GDL.
%   dyn = datos_dinamicos_cobot();
%
% De donde salen: exportacion de SolidWorks (Simscape Multibody Link, Final_assembly.xml).
% Cada eslabon = todas las piezas de su subensamble (incluye el motor que va montado en el).
%   L1 = SubEnsamble1 (lleva el motor de q2)    L2 = SubEnsamble2 (lleva el motor de q3)
%   L3 = SubEnsamble3 (lleva el motor de q4)    L4 = SubEnsamble4 (conector + tubo + GRIPPER + servo)
%   La base (con el motor de q1) no se mueve: se da solo como referencia.
%
% Version con el gripper (Gripper_New, exportacion del 24-nov-2026):
%   - a4 = 0.280 m: TCP en el centro de las yemas de los dedos.
%   - Gripper: 79 g del CAD + servo de 70 g (pesado; como no esta en el CAD se puso en el
%     centro de la carcasa superior, a 148 mm del eje de q4). m_carga de par_cobot = la pieza.
%   - Motores: se usa 0.7627 kg (exportacion anterior, coincide con la ficha: 762 g). En la
%     exportacion nueva el motor sale con 0.248 kg porque cambio su material en SolidWorks.
%
% Convenciones (las mismas de Cobot_4GDL_CLIK_Gemelo.m):
%   - DH estandar; theta_i = signo_dh(i)*q_i + theta_off(i); q = angulo de motor desde el REPOSO.
%   - c  : centro de masa en el MARCO DH i del eslabon i [m]  (marco i = el que sale de la fila i).
%   - I  : tensor de inercia respecto al CENTRO DE MASA, con los ejes del marco DH i [kg*m^2].
%   - c0 : centro de masa en el marco BASE con el brazo en REPOSO (q = 0) [m]. z hacia arriba,
%          piso en z = -0.074 m.
%   Validado: el centro de masa calculado con la DH coincide con el CAD en 20 posturas al azar
%   (error < 0.01 mm).
% *** Las masas usan la DENSIDAD asignada en SolidWorks. Si las piezas impresas en PETG tienen
%     relleno < 100 %, pesan menos: lo ideal es pesar cada eslabon real y escalar. ***

dyn.a         = [0 0.41761 0.38000 0.28000];      % [m]  (a4 = eje de q4 -> centro de los dedos)
dyn.alpha     = [-pi/2 0 0 0];                    % [rad]
dyn.d         = [0.17995 -0.07550 0 0];           % [m]
dyn.theta_off = deg2rad([0 13.091 -165.361 180]); % [rad]
dyn.signo_dh  = [1 1 -1 1];
dyn.g         = [0; 0; -9.80665];                 % gravedad en el marco base [m/s^2]

% Eslabon 1: SHF14 0.0382 kg, Cople_M_C_1 0.2858 kg, V5______ 0.0058 kg, 8108-48______1 0.7627
% kg, Cople_M_C_1.12 0.0915 kg, Tapa_Cople_M_C_2 0.0774 kg
dyn.link(1).nombre = 'L1';
dyn.link(1).m  = 1.261353;                         % [kg]
dyn.link(1).c  = [-0.005211; 0.026883; -0.001154];      % [m] marco DH 1
dyn.link(1).I  = [4.215104e-03 2.192884e-04 7.606507e-06; 2.192884e-04 1.440248e-03 -3.302175e-05; 7.606507e-06 -3.302175e-05 4.663061e-03];   % [kg*m^2]
dyn.link(1).c0 = [-0.005211; -0.001154; 0.153067];      % [m] marco base, reposo

% Eslabon 2: Tubo_B_Eslabon_1 0.1866 kg, Cople_M_C_4 0.3719 kg, Conector_tubo_motor 0.1172 kg,
% V5______ 0.0058 kg, 8108-48______1 0.7627 kg, Tapa_Cople_M_C_2 0.0774 kg
dyn.link(2).nombre = 'L2';
dyn.link(2).m  = 1.521438;                         % [kg]
dyn.link(2).c  = [-0.058517; 0.025246; 0.001401];      % [m] marco DH 2
dyn.link(2).I  = [3.871169e-03 -5.938022e-06 1.430694e-04; -5.938022e-06 2.661959e-02 4.551793e-05; 1.430694e-04 4.551793e-05 2.935051e-02];   % [kg*m^2]
dyn.link(2).c0 = [0.344043; -0.074099; 0.074026];      % [m] marco base, reposo

% Eslabon 3: Conector_tubo_motor 0.1172 kg, Tubo_B_Eslabon_2 0.1473 kg, Cople_M_C_3 0.1390 kg,
% V5______ 0.0058 kg, 8108-48______1 0.7627 kg, Tapa_Cople_M_C_2 0.0774 kg
dyn.link(3).nombre = 'L3';
dyn.link(3).m  = 1.249316;                         % [kg]
dyn.link(3).c  = [-0.062273; -0.000167; 0.073830];      % [m] marco DH 3
dyn.link(3).I  = [9.972645e-04 1.314823e-05 -1.132167e-04; 1.314823e-05 2.000133e-02 4.850513e-06; -1.132167e-04 4.850513e-06 2.014357e-02];   % [kg*m^2]
dyn.link(3).c0 = [0.125443; -0.001670; 0.233055];      % [m] marco base, reposo

% Eslabon 4: Conector_tubo_motor 0.1172 kg, Tubo_B_Eslabon_3 0.0491 kg, Backup of bottom-housing
% 0.0101 kg, Engrane_Grande_01 0.0036 kg, Backup of top-housing 0.0434 kg, Engrane_Grande_02
% 0.0036 kg, Engrane_pequeño_2 0.0015 kg, Engrane_pequeño_1 0.0018 kg, bottom-arm-print-x2 0.0013
% kg, bottom-arm-print-x2 0.0013 kg, top-arm-print-x2 0.0010 kg, top-arm-print-x2 0.0010 kg, top-
% left-finger 0.0024 kg, top-right-finger 0.0024 kg, center-spacer 0.0006 kg, bottom-right-finger
% 0.0025 kg, bottom-left-finger 0.0025 kg
% + Servo del gripper 0.0700 kg (supuesto en la carcasa superior)
dyn.link(4).nombre = 'L4';
dyn.link(4).m  = 0.315544;                         % [kg]
dyn.link(4).c  = [-0.188765; -0.003552; 0.002314];      % [m] marco DH 4
dyn.link(4).I  = [1.816284e-04 6.375191e-05 5.274544e-05; 6.375191e-05 1.944059e-03 -1.715856e-06; 5.274544e-05 -1.715856e-06 1.952042e-03];   % [kg*m^2]
dyn.link(4).c0 = [0.152809; -0.073186; 0.222871];      % [m] marco base, reposo

dyn.base.m  = 2.040243;   % [kg] (no se mueve)
dyn.base.c0 = [-0.000448; -0.000242; -0.040070];   % [m]

dyn.gripper.m = 0.149268;   % [kg] gripper + servo (ya incluido en el eslabon 4)
dyn.gripper.c_desde_q4 = [0.161246; -0.007507; 0.000615];   % [m] su centro de masa, x desde el eje de q4

dyn.m_total_movil = sum([dyn.link.m]);   % masa que mueven los motores [kg]
end
