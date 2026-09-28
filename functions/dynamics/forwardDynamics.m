function qdd = forwardDynamics(arm, q, qd, tau)
% Dinamica diretta
%
% Data la coppia applicata, calcola l'accelerazione di giunto
% invertendo la matrice di inerzia:
%
%   qdd = M(q)^{-1} ( tau - C(q,qd) qd - G(q) )

% OUTPUT:
%   qdd - accelerazione di giunto [3x1]
%

q = q(:); qd = qd(:); tau = tau(:);
[M, C, G] = computeDynamicsArm(arm, q, qd);
qdd = M \ (tau - C*qd - G);

end
