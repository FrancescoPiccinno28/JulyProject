function [Q, QD, TAU, info] = simulateArmTracking(arm, Qref, QDref, QDDref, dt, Kp, Kd)
% Simulazione dinamica del braccio che insegue una
% traiettoria di riferimento tramite controllo "computed torque".
%
% A ogni passo:
%   1) il controllore calcola la coppia   tau = computedTorqueControl(...)
%   2) la coppia (tenuta costante nel passo, zero-order hold) viene
%      applicata alla dinamica ditetta e lo stato viene integrato con
%      Runge-Kutta di 4 ordine (RK4):
%          qdd = M(q)^{-1} ( tau - C(q,qd) qd - G(q) )
%

n = arm.n;
N = size(Qref, 2);

Q   = zeros(n, N);
QD  = zeros(n, N);
TAU = zeros(n, N);

% Stato iniziale = riferimento iniziale (errore nullo alla partenza)
q  = Qref(:,1);
qd = QDref(:,1);

for i = 1:N
    % 1) Coppia di controllo per inseguire il riferimento al passo i
    tau = computedTorqueControl(arm, q, qd, ...
        Qref(:,i), QDref(:,i), QDDref(:,i), Kp, Kd);

    % Registro stato e coppia correnti
    Q(:,i)   = q;
    QD(:,i)  = qd;
    TAU(:,i) = tau;

    % 2) Integrazione RK4 della dinamica diretta (coppia ZOH nel passo)
    [q, qd] = rk4Step(arm, q, qd, tau, dt);
end

info.maxPosErr = max(abs(Qref - Q), [], 'all');
info.maxVelErr = max(abs(QDref - QD), [], 'all');

end

% ======================================================================
function [q_next, qd_next] = rk4Step(arm, q, qd, tau, dt)
% Un passo di Runge-Kutta 4 sullo stato [q; qd] con coppia
% costante nel passo. La derivata dello stato e':
%   d/dt [q; qd] = [ qd ; forwardDynamics(q, qd, tau) ]

[k1q, k1v] = deriv(arm, q,               qd,               tau);
[k2q, k2v] = deriv(arm, q + 0.5*dt*k1q,  qd + 0.5*dt*k1v,  tau);
[k3q, k3v] = deriv(arm, q + 0.5*dt*k2q,  qd + 0.5*dt*k2v,  tau);
[k4q, k4v] = deriv(arm, q + dt*k3q,      qd + dt*k3v,      tau);

q_next  = q  + (dt/6)*(k1q + 2*k2q + 2*k3q + k4q);
qd_next = qd + (dt/6)*(k1v + 2*k2v + 2*k3v + k4v);
end

% ----------------------------------------------------------------------
function [dq, dv] = deriv(arm, q, qd, tau)
% Derivata dello stato: dq = qd, dv = qdd (dinamica diretta).
dq = qd;
dv = forwardDynamics(arm, q, qd, tau);
end
