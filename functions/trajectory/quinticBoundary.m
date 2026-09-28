function [q, qd, qdd] = quinticBoundary(q0, qd0, qdd0, qf, qdf, qddf, tf, t)
% Traiettoria polinomiale quintica  con
% condizioni  GENERALI su posizione, velocita' e
% accelerazione agli estremi

% Generalizzazione di quinticTrajectory.
% Serve, a far arrivare l'ee al rilascio con una velocita' voluta



%vettori colonna
q0=q0(:); qd0=qd0(:); qdd0=qdd0(:);
qf=qf(:); qdf=qdf(:); qddf=qddf(:);
t = t(:)';                      % riga [1xN]

dq = qf - q0;

%condizioni iniziali
a0 = q0;
a1 = qd0;
a2 = qdd0/2;

a3 = ( 20*dq - (8*qdf + 12*qd0)*tf - (3*qdd0 - qddf)*tf^2 ) / (2*tf^3);
a4 = (-30*dq + (14*qdf + 16*qd0)*tf + (3*qdd0 - 2*qddf)*tf^2 ) / (2*tf^4);
a5 = ( 12*dq - (6*qdf + 6*qd0)*tf - (qdd0 - qddf)*tf^2 ) / (2*tf^5);

% saturo t in 0,tf]
t = min(max(t, 0), tf);

q   = a0 + a1.*t + a2.*t.^2 + a3.*t.^3 + a4.*t.^4 + a5.*t.^5;
qd  = a1 + 2*a2.*t + 3*a3.*t.^2 + 4*a4.*t.^3 + 5*a5.*t.^4;
qdd = 2*a2 + 6*a3.*t + 12*a4.*t.^2 + 20*a5.*t.^3;

end
