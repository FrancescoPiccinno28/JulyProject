function F_ee = torqueToEndEffectorForce(arm, q, tau, includeGravity)
% Forza esercitata all'end-effector ricavata 
% dalle coppie di giunto (statica inversa).
%
% Invertendo la relazione  tau = G(q) + Jv(q)^T * F_ee , la forza
% all'EE si recupera come:
%
%   F_ee = (Jv^T)^+ * ( tau - G(q) )
%
% dove (Jv^T)^+ e' la pseudo-inversa (robusta vicino alle singolarita').
%  Si trova la forza che subisce l'end effector, in base a quali coppie si
%  hanno sui giunti
%
% INPUT:
%   arm           - modello braccio (createArmModel.m)
%   q             - configurazione [nx1]
%   tau           - coppie di giunto [nx1]
%   includeGravity-  sottrarre G(q) prima di invertire
%
% OUTPUT:
%   F_ee - forza all'EE [3x1] (stessa terna di geometricJacobian)


if nargin < 4, includeGravity = true; end

q = q(:);
tau = tau(:);

J = geometricJacobian(arm, q);
Jv = J(1:3, :);

if includeGravity
    [~, ~, G] = computeDynamicsArm(arm, q, zeros(arm.n,1));
    tau = tau - G;
end

F_ee = pinv(Jv') * tau;

end
