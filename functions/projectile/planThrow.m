function throwPlan = planThrow(pRelease, pTarget, T, g)

%calcolo vel. di rilascio per far arrivare palla nel bersaglio,
% noto il punto di rilascio e il tempo di volo
%

%vettori colonna
pRelease = pRelease(:);
pTarget  = pTarget(:);

%impongo p(T) = pTarget
v_xy = (pTarget(1:2) - pRelease(1:2)) / T;
v_z  = (pTarget(3) - pRelease(3) + 0.5*g*T^2) / T;
v0 = [v_xy; v_z];

%parametri del lancio
throwPlan.v0    = v0;
throwPlan.T     = T;
throwPlan.speed = norm(v0);
throwPlan.angle = atan2d(v_z, norm(v_xy));

% Campiono la parabola
ball.L = pRelease; ball.v0 = v0; ball.g = g;
tt = linspace(0, T, 60);
throwPlan.arc = ballTrajectory(ball, tt);

% Troca l'apice della parabola
%caso limite se traiettoria verso il basso o apice raggiunto fuori dalla
%traiettoria voluta
tApex = max(0, min(T, v_z/g));
apex = ballTrajectory(ball, tApex);
throwPlan.apexZ = apex(3);

end
