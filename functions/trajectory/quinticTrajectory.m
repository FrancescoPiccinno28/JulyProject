function [q, qd, qdd] = quinticTrajectory(q0, qf, tf, t)
% Traiettoria polinomiale quintica 
% vel. e acc. nulle agli estremi

q0 = q0(:);
qf = qf(:);
Dq = qf - q0;
t = t(:)';                 % vettore riga
T = numel(t);
n = numel(q0);

% Coefficienti per ciascun grado di liberta'
% q(0)=q0, q(tf)=qf, qd(0)=qd(tf)=0, qdd(0)=qdd(tf)=0
a3 = 10*Dq/tf^3;
a4 = -15*Dq/tf^4;
a5 = 6*Dq/tf^5;

%preallocazione per velocizzare
q   = zeros(n, T);
qd  = zeros(n, T);
qdd = zeros(n, T);

for k = 1:T
    tk = min(max(t(k), 0), tf);   % saturo tra  [0,tf]

    %Polinomio e derivate
    q(:,k)   = q0 + a3*tk^3 + a4*tk^4 + a5*tk^5;
    qd(:,k)  = 3*a3*tk^2 + 4*a4*tk^3 + 5*a5*tk^4;
    qdd(:,k) = 6*a3*tk   + 12*a4*tk^2 + 20*a5*tk^3;
end

end
