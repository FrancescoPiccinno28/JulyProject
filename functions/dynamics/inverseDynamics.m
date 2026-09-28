function tau = inverseDynamics(arm, q, qd, qdd)
%
% Calcola le coppie di giunto necessarie a realizzare una certa
% accel.

%
% INPUT:
%   arm - modello braccio (createArmModel.m)
%   q   - configurazione [3x1]
%   qd  - velocita' di giunto [3x1]
%   qdd - accelerazione di giunto [3x1]
%
% OUTPUT:
%   tau - coppie di giunto [3x1]
%


q = q(:); qd = qd(:); qdd = qdd(:);
[M, C, G] = computeDynamicsArm(arm, q, qd);
tau = M*qdd + C*qd + G;

end
