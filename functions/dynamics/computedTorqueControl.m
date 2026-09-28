function tau = computedTorqueControl(arm, q, qd, q_ref, qd_ref, qdd_ref, Kp, Kd)
%COMPUTEDTORQUECONTROL Legge di controllo "computed torque" (controllo
% a dinamica inversa) per il braccio.
%
% Traiettoria di riferimento: (q_ref, qd_ref, qdd_ref)
% stato attuale (q, qd)
% la coppia comandata e':
%
%   a   = qdd_ref + Kd.*(qd_ref - qd) + Kp.*(q_ref - q)   % accel. comandata
%   tau = M(q) a + C(q,qd) qd + G(q)
%
% equazione del moto  M qdd + C qd + G = tau 
% dinamica dell'errore (ottenuta sostituendo tau)  e = q_ref - q :
%
%   e_ddot + Kd.*e_dot + Kp.*e = 0
%
% converge a zero se Kp, Kd > 0 (con modello esatto).
% la coppia determina il moto: viene poi passata alla dinamica
% diretta (forwardDynamics) per calcolare l'accelerazione effettiva.

q = q(:); 
qd = qd(:);
q_ref = q_ref(:); 
qd_ref = qd_ref(:); 
qdd_ref = qdd_ref(:);

Kp = Kp(:); Kd = Kd(:);

[M, C, G] = computeDynamicsArm(arm, q, qd);

e  = q_ref - q;
ed = qd_ref - qd;
a = qdd_ref + Kd.*ed + Kp.*e;   % accelerazione comandata
tau = M*a + C*qd + G;



end
