function [tau, tau_force, G] = endEffectorForceToTorque(arm, q, F_ee, includeGravity)
%ENDEFFECTORFORCETOTORQUE Coppie di giunto necessarie a esercitare una
% forza all'end-effector (statica del manipolatore).
%
% Per il principio dei lavori virtuali, una forza F applicata dall'EE si
% trasmette ai giunti tramite la TRASPOSTA dello Jacobiano:
%
%   tau_force = Jv(q)^T * F_ee
%
% Per mantenere il braccio in equilibrio mentre esercita la forza serve
% anche compensare la gravita' G(q). La coppia totale ai motori e':
%
%   tau = G(q) + Jv(q)^T * F_ee
%
% dove Jv (3xn) e' la parte LINEARE dello Jacobiano geometrico (la forza
% e' un vettore puro, senza momento applicato).
%
% INPUT:
%   arm           - modello braccio (createArmModel.m)
%   q             - configurazione [nx1]
%   F_ee          - forza all'EE [3x1] (nel frame base del braccio;
%                   coincide col world se la base ha yaw = 0)
%   includeGravity- (opz., default true) includere G(q)
%
% OUTPUT:
%   tau       - coppie totali [nx1]
%   tau_force - contributo della sola forza (Jv^T F) [nx1]
%   G         - contributo gravitazionale [nx1]
%
% Usa geometricJacobian e computeDynamicsArm; nessuna toolbox.

if nargin < 4, includeGravity = true; end

q = q(:);
F_ee = F_ee(:);

J = geometricJacobian(arm, q);
Jv = J(1:3, :);                 % parte lineare 3xn

tau_force = Jv' * F_ee;

if includeGravity
    [~, ~, G] = computeDynamicsArm(arm, q, zeros(arm.n,1));
else
    G = zeros(arm.n, 1);
end

tau = tau_force + G;

end
