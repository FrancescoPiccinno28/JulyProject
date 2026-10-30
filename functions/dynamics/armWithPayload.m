function arm2 = armWithPayload(arm, dm)
% Copia del braccio con massa extra dm [kg] sull'ultimo link: payload NON
% noto al controllore (modello d'impianto != modello del controllore).
arm2 = arm;
i = arm.n;
arm2.m(i) = arm.m(i) + dm;
l = arm.link_length(i);
Ixx = (1/12)*arm2.m(i)*l^2;                 % asta sottile
arm2.I{i} = diag([Ixx, Ixx, 0.5*arm2.m(i)*arm.r(i)^2]);
end
