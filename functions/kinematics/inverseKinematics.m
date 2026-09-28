function [q, info] = inverseKinematics(arm, p_des, q0, opts)
% Cinematica inversa NUMERICA (solo posizione) del
% braccio 3 DOF,  metodo di Newton basato sullo
% Jacobiano (damped least squares / Levenberg-Marquardt).
%
%   arm   - struttura modello braccio (createArmModel.m)
%   p_des - posizione desiderata dell'end-effector [3x1] nel frame 0
%   q0    - configurazione iniziale [3x1] (guess)
%   opts  - struct con campi:
%             .maxIter (default 200)
%             .tol     (default 1e-6)  tolleranza sull'errore 
%             .lambda  (default 1e-2)  fattore di smorzamento
%             .alpha   (default 1.0)   passo

%   q    - configurazione trovata [3x1]
%  info - struct con .converged, .iter, .err (norma errore finale)


if nargin < 4 || isempty(opts), opts = struct(); end
if ~isfield(opts, 'maxIter'), opts.maxIter = 200;  end
if ~isfield(opts, 'tol'),     opts.tol     = 1e-6; end
if ~isfield(opts, 'lambda'),  opts.lambda  = 1e-2; end
if ~isfield(opts, 'alpha'),   opts.alpha   = 1.0;  end

q = q0(:);
p_des = p_des(:);
I3 = eye(3);
converged = false;
it = 0;

for it = 1:opts.maxIter
    T_ee = forwardKinematics(arm, q);
    p = T_ee(1:3, 4);
    e = p_des - p;

    if norm(e) < opts.tol
        converged = true;
        break;
    end

    J = geometricJacobian(arm, q);
    Jv = J(1:3, :);   % solo posizione

    % Damped least squares (robusto vicino alle singolarita')
    Jpinv = Jv' / (Jv*Jv' + (opts.lambda^2)*I3);
    dq = Jpinv * e;

    q = q + opts.alpha * dq;

    % Wrap degli angoli in [-pi, pi]
    q = atan2(sin(q), cos(q));

    % Saturazione ai limiti articolari, se definiti
    if isfield(arm, 'qlim')
        q = min(max(q, arm.qlim(:,1)), arm.qlim(:,2));
    end
end

T_ee = forwardKinematics(arm, q);
info.converged = converged;
info.iter = it;
info.err = norm(p_des - T_ee(1:3, 4));

end
