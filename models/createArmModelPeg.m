function arm = createArmModelPeg()
% Braccio per il TASK 9 (peg-in-hole FRONTALE con avvitamento).
%
% Parte dal braccio antropomorfo a 3 giunti di createArmModel (vita, spalla,
% gomito) e aggiunge un GIUNTO DI SPIN dell'utensile (avvitatore) attorno
% all'asse dell'AVAMBRACCIO: cosi' la vite entra IN AVANTI nel piano (il
% braccio si distende verso il piano e avvita lungo la propria direzione di
% reach), non "di taglio".
%
% Per far ruotare lo spin attorno all'avambraccio serve un frame di
% RIORIENTAMENTO: con la convenzione DH l'asse di un giunto e' il suo z, ma
% l'avambraccio e' la direzione x dell'end-effector. Si aggiunge quindi:
%   - giunto 4: frame FISSO di riorientamento (q4 tenuto a 0) che porta l'asse
%               z sull'avambraccio (offset theta=-pi/2, twist alpha=-pi/2);
%   - giunto 5: SPIN vero e proprio (theta=q5) attorno a z4 = avambraccio, con
%               l'utensile esteso di Ltool lungo z4. La punta (frame 5) sta
%               sull'asse di spin, quindi ruotare q5 avvita senza spostare la
%               punta (avvitamento puro, frontale).
%
% NB: createArmModel NON e' modificato; questo modello e' usato SOLO dal
% task9, cosi' gli altri task restano a 3 giunti.

arm = createArmModel();        % 3-DOF di base (invariato)
arm.name  = 'Arm5DOF_peg';
arm.n     = 5;
arm.Ltool = 0.08;              % lunghezza utensile [m]

% giunto 4: riorientamento FISSO (porta z sull'avambraccio); giunto 5: spin
arm.DH(4,:) = [0, -pi/2, 0,         -pi/2];   % fisso (q4 = 0)
arm.DH(5,:) = [0,  0,    arm.Ltool,  0   ];   % spin q5, utensile lungo z4

% --- parametri dinamici dei link 4 (polso) e 5 (utensile) ---
m4 = 0.15; r4 = 0.02;          % blocco polso/riorientamento
mt = 0.30; rt = 0.02;          % utensile
arm.m           = [arm.m, m4, mt];
arm.r           = [arm.r, r4, rt];
arm.link_length = [arm.link_length, 0.02, arm.Ltool];
arm.com{4} = [0; 0; 0];
arm.com{5} = [0; 0; -arm.Ltool/2];
arm.I{4} = diag([2e-3, 2e-3, 2e-3]);                 % inerzia modesta (condiziona M)
It = (1/12)*mt*arm.Ltool^2;  Il = 0.5*mt*rt^2;       % utensile: asta sottile lungo z (spin)
arm.I{5} = diag([It, It, Il]);

% limiti: giunto 4 praticamente bloccato; giunto 5 (spin) generoso
arm.qlim = [arm.qlim; -pi/8, pi/8; -10*pi, 10*pi];

end
