function arm = createArmModelPeg()
% Braccio 4-DOF per il TASK 9 (peg-in-hole).
%
% E' il braccio antropomorfo a 3 giunti di createArmModel (vita, spalla,
% gomito) con in piu' un 4o GIUNTO ROTOIDALE di SPIN dell'utensile
% (trapano/avvitatore) attorno al proprio asse di approccio z3.
%
% NB: createArmModel NON e' modificato; questo modello e' usato SOLO dal
% task9, cosi' gli altri task restano a 3 giunti.
%
% Il 4o giunto ruota l'utensile attorno a z3 (asse dell'avvitatore) e lo
% estende di Ltool lungo z3: la punta (frame 4) sta SULL'asse di spin, quindi
% ruotare q4 fa girare la vite senza spostarne la punta (avvitamento puro).

arm = createArmModel();        % parte dal braccio 3-DOF (invariato)
arm.name  = 'Arm4DOF_peg';
arm.n     = 4;
arm.Ltool = 0.08;              % lunghezza utensile [m]

% 4o giunto DH: d = Ltool (utensile lungo z3), theta = q4 (spin attorno a z3)
arm.DH(4,:) = [0, 0, arm.Ltool, 0];

% --- parametri dinamici del 4o link (utensile: asta sottile lungo z) ---
mt = 0.3;  rt = 0.02;
arm.m           = [arm.m, mt];
arm.r           = [arm.r, rt];
arm.link_length = [arm.link_length, arm.Ltool];
arm.com{4}      = [0; 0; -arm.Ltool/2];         % baricentro a meta' utensile (lungo z)
It = (1/12)*mt*arm.Ltool^2;  Il = 0.5*mt*rt^2;  % asse longitudinale = z (asse di spin)
arm.I{4}        = diag([It, It, Il]);

% limite del giunto di spin: generoso (consente piu' giri di avvitamento)
arm.qlim = [arm.qlim; -10*pi, 10*pi];

end
