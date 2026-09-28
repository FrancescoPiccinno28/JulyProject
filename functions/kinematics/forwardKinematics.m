% {  arm - modello braccio (createArmModel.m), con campo DH
%         [a, alpha, d, theta_offset] per ciascun giunto
%   q   - vettore [3x1] delle variabili di giunto (radianti)

%   T_ee  - matrice omogenea 4x4 base -> end-effector
%   T_all - cell array {1..n+1} con le trasformazioni cumulate dal
%           frame 0 a ciascun frame (T_all{1}=I, ... T_all{n+1}=T_ee).
%           (serve per diesgno e Jacobiano)

function [T_ee, T_all] = forwardKinematics(arm, q)


n = arm.n;
q = q(:);

T = eye(4);
T_all = cell(1, n+1);
T_all{1} = T;   % frame 0 (base del braccio)

for i = 1:n
    a     = arm.DH(i,1);
    alpha = arm.DH(i,2);
    d     = arm.DH(i,3);
    theta = arm.DH(i,4) + q(i);   % offset + variabile di giunto

    Ai = dhTransform(a, alpha, d, theta);
    T = T * Ai;
    T_all{i+1} = T;
end

T_ee = T;

end
