function J = geometricJacobian(arm, q)
%N Jacobiano geometrico dell'end-effector del braccio
% 3 DOF, espresso nel frame 0 

% J   - Jacobiano geometrico 6xn: righe 1-3 lineare, 4-6 angolare.


n = arm.n;
[~, T_all] = forwardKinematics(arm, q);

% Posizione dell'end-effector nel frame 0
p_ee = T_all{n+1}(1:3, 4);

J = zeros(6, n);

for i = 1:n
    T_prev = T_all{i};          % frame i-1 (T_all{1} e' il frame 0)
    z_prev = T_prev(1:3, 3);    % asse z del frame i-1
    p_prev = T_prev(1:3, 4);    % origine del frame i-1

    % Giunto rotoidale
    Jv = cross(z_prev, p_ee - p_prev);  % parte lineare
    Jw = z_prev;                        % parte angolare

    J(:, i) = [Jv; Jw];
end

end
