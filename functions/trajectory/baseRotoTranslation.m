function [QB, QBd, TIME] = baseRotoTranslation(qb0, qbf, tf, dt)
% Traiettoria di roto-traslazione della base mobile.
%
% Genera il moto della base tra le pose qb0 e qbf (entrambe [x;y;theta])
% Interpolazione con profilo polinomiale quintico

qb0 = qb0(:);
qbf = qbf(:);

% Differenza angolare minima tra -pi,pi per non fare giri a vuoto
dth = atan2(sin(qbf(3) - qb0(3)), cos(qbf(3) - qb0(3)));
qbf_eq = [qbf(1); qbf(2); qb0(3) + dth];

t = 0:dt:tf;
[QB, QBd, ~] = quinticTrajectory(qb0, qbf_eq, tf, t);
TIME = t;

end
