function tau = par_cobot(q, qd, qdd, dyn, m_carga)
% PAR_COBOT  Dinamica inversa (Newton-Euler) del cobot 4 GDL.
%   tau = par_cobot(q, qd, qdd, dyn, m_carga)
%   q, qd, qdd : 4x1 angulos de MOTOR desde el reposo [rad], [rad/s], [rad/s^2]
%   dyn        : datos_dinamicos_cobot()
%   m_carga    : masa puntual en la punta (la pieza; el servo ya va en el eslabon 4) [kg] (opcional, 0 por defecto)
%   tau        : 4x1 par en el eje de SALIDA de cada motor [N*m]; el signo es el sentido de +q.
%   Con qd = qdd = 0 da solo el par para sostener contra la gravedad.
% No incluye friccion ni la inercia del rotor del motor (no estan en el CAD).
    if nargin < 5, m_carga = 0; end
    q = q(:); qd = qd(:); qdd = qdd(:); s = dyn.signo_dh(:);
    th = s.*q + dyn.theta_off(:); thd = s.*qd; thdd = s.*qdd;
    o = zeros(3,5); z = zeros(3,5); R = zeros(3,3,5);
    T = eye(4); z(:,1) = [0;0;1]; R(:,:,1) = eye(3);
    for i = 1:4
        T = T*dh(dyn.a(i), dyn.alpha(i), dyn.d(i), th(i));
        o(:,i+1) = T(1:3,4); z(:,i+1) = T(1:3,3); R(:,:,i+1) = T(1:3,1:3);
    end
    w = zeros(3,1); dw = zeros(3,1); ao = -dyn.g;          % truco: acelerar la base contra g
    W = zeros(3,4); DW = zeros(3,4); AC = zeros(3,4); AO = zeros(3,4);
    for i = 1:4
        zi = z(:,i); wn = w + zi*thd(i);
        dw = dw + zi*thdd(i) + cross(w, zi*thd(i)); w = wn;
        r = o(:,i+1) - o(:,i);
        ao = ao + cross(dw,r) + cross(w,cross(w,r));
        c = R(:,:,i+1)*dyn.link(i).c;
        AC(:,i) = ao + cross(dw,c) + cross(w,cross(w,c));
        W(:,i) = w; DW(:,i) = dw; AO(:,i) = ao;
    end
    f = m_carga*AO(:,4); n = zeros(3,1); tau = zeros(4,1);
    for i = 4:-1:1
        Ri = R(:,:,i+1); I = Ri*dyn.link(i).I*Ri.';
        ci = o(:,i+1) + Ri*dyn.link(i).c; F = dyn.link(i).m*AC(:,i);
        n = n + cross(o(:,i+1)-o(:,i), f) + cross(ci-o(:,i), F) + I*DW(:,i) + cross(W(:,i), I*W(:,i));
        f = f + F;
        tau(i) = s(i)*(n.'*z(:,i));
    end
end

function T = dh(a, alpha, d, theta)
    ct = cos(theta); st = sin(theta); ca = cos(alpha); sa = sin(alpha);
    T = [ct -st*ca st*sa a*ct; st ct*ca -ct*sa a*st; 0 sa ca d; 0 0 0 1];
end
