function task5_forcePush()
% Task 5: il robot SPINGE un blocco con forza controllata.
%
% Grandezze calcolate:
%  AMBIENTE (perche' il blocco si muova):
%     - spunto (attrito statico):   Fs = mu_s * m * g
%     - durante il moto (Newton):   F(t) = m*a(t) + mu_k*m*g
%
%   Lato ROBOT - statica del
%   manipolatore, tramite la trasposta dello Jacobiano:
%     tau = G(q) + Jv(q)^T * F_ee
%   e, in senso inverso (verifica), la forza si recupera dai torque:
%     F_ee = (Jv^T)^+ (tau - G)
%
% Fasi:
%   A  avvicinamento al contatto (F = 0)
%   B  spunto: la forza sale fino a Fs, il blocco e' ancora fermo
%   C  spinta: il blocco si muove (F = m*a + Fk), l'EE lo seguita
%   D  rilascio della forza
%   E  ritiro del braccio (il blocco resta nella nuova posizione)
%
% Il moto e' quasi-statico (lento): i termini d'inerzia del BRACCIO sono
% trascurabili e la coppia e' dominata da gravita' + trasmissione della
% forza di contatto.
%


ensurePath();

fprintf('\n===== TASK 5: SPINTA DI UN BLOCCO (forze) =====\n');

% ------------------------------------------------------------------
% MODELLI E SCENA
% ------------------------------------------------------------------
robot   = createRobotModel();
objects = createPushScene();
arm     = robot.arm;
qb      = objects.basePose;         % base fissa, yaw = 0
block   = objects.block;

ikopts.tol = 1e-6; ikopts.maxIter = 300;

% Forze d'attrito (soglie)
[Fs, Fk] = frictionForces(block);
fprintf('Blocco: m=%.1f kg, mu_s=%.2f, mu_k=%.2f\n', block.mass, block.mu_s, block.mu_k);
fprintf('Forza di SPUNTO (statico) Fs = %.2f N;  attrito dinamico Fk = %.2f N\n', Fs, Fk);

% ------------------------------------------------------------------
% CAPACITA' DI FORZA nella posa di contatto (limite di coppia)
% ------------------------------------------------------------------
q_contact = inverseKinematicsWorld(robot, qb, objects.contact0, robot.q0.arm, ikopts);
J = geometricJacobian(arm, q_contact); Jv = J(1:3,:);
dir = objects.push.dir(:);
% tau_force = Jv^T (f*dir) -> f_max quando max|tau_force| = tauLimit
unitTau = Jv' * dir;
fCap = objects.tauLimit / max(abs(unitTau));
fprintf('Capacita'' di forza in +x (|tau|<=%.0f Nm): F_max ~ %.1f N ', objects.tauLimit, fCap);
if fCap > Fs
    fprintf('=> sufficiente a smuovere il blocco (Fs=%.1f N).\n', Fs);
else
    fprintf('=> INSUFFICIENTE per lo spunto (Fs=%.1f N).\n', Fs);
end

% ------------------------------------------------------------------
% CONFIGURAZIONI CHIAVE (IK)
% ------------------------------------------------------------------
eeStart = objects.contact0 + [-objects.approachGap; 0; objects.approachGap];
q_start = inverseKinematicsWorld(robot, qb, eeStart, robot.q0.arm, ikopts);
d = objects.push.distance;
q_pushEnd = inverseKinematicsWorld(robot, qb, objects.contact0 + [d;0;0], q_contact, ikopts);

% ------------------------------------------------------------------
% 4) TIMELINE: Q(t) braccio, QB(t) base, forza F(t), posizione blocco xB(t)
%    La spinta e' piu' lunga della portata del braccio: durante la
%    spinta la BASE avanza seguendo il blocco, mentre il braccio
%    mantiene la postura di contatto (q_contact).
% ------------------------------------------------------------------
dt = 0.03;
Tapp = 1.5; Tbrk = 1.2; Tpush = 2.8; Trel = 0.8; Tret = 1.5;

Q = []; QB = []; Fmag = []; xB = []; TIME = []; tg = 0;
qb0 = objects.basePose(:);            % [0;0;0]

% --- FASE A: avvicinamento (base ferma, F = 0, blocco fermo) ---
t = 0:dt:Tapp; [Qs,~,~] = quinticTrajectory(q_start, q_contact, Tapp, t);
m = numel(t);
Q = [Q, Qs]; QB = [QB, repmat(qb0,1,m)]; Fmag = [Fmag, zeros(1,m)];
xB = [xB, zeros(1,m)]; TIME = [TIME, tg+t]; tg = tg+Tapp;

% --- FASE B: spunto (base+braccio fermi, F: 0 -> Fs, blocco fermo) ---
t = 0:dt:Tbrk; [s,~,~] = quinticTrajectory(0, 1, Tbrk, t); m = numel(t);
Q = [Q, repmat(q_contact,1,m)]; QB = [QB, repmat(qb0,1,m)]; Fmag = [Fmag, Fs*s];
xB = [xB, zeros(1,m)]; TIME = [TIME, tg+t]; tg = tg+Tbrk;

% --- FASE C: spinta. Il blocco va 0->d (quintico); la base segue il blocco e il braccio
%    resta in q_contact,-----

t = 0:dt:Tpush; [xb, ~, ab] = quinticTrajectory(0, d, Tpush, t); m = numel(t);
QBpush = [qb0(1)+xb; zeros(1,m); zeros(1,m)];   % base trasla di xb in +x
Fpush = block.mass*ab + Fk;                     % Newton + attrito dinamico
Q = [Q, repmat(q_contact,1,m)]; QB = [QB, QBpush]; Fmag = [Fmag, Fpush];
xB = [xB, xb]; TIME = [TIME, tg+t]; tg = tg+Tpush;

qbEnd = [qb0(1)+d; 0; 0];   % posa base a fine spinta

% --- FASE D: rilascio (base+braccio fermi a fine corsa, F: Fk -> 0) ---
t = 0:dt:Trel; [s,~,~] = quinticTrajectory(1, 0, Trel, t); m = numel(t);
Q = [Q, repmat(q_pushEnd,1,m)]; QB = [QB, repmat(qbEnd,1,m)]; Fmag = [Fmag, Fk*s];
xB = [xB, d*ones(1,m)]; TIME = [TIME, tg+t]; tg = tg+Trel;

% --- FASE E: ritiro del braccio (base ferma, F = 0, blocco resta a d) ---
t = 0:dt:Tret; [Qs,~,~] = quinticTrajectory(q_pushEnd, q_start, Tret, t); m = numel(t);
Q = [Q, Qs]; QB = [QB, repmat(qbEnd,1,m)]; Fmag = [Fmag, zeros(1,m)];
xB = [xB, d*ones(1,m)]; TIME = [TIME, tg+t];

nStep = size(Q,2);
fprintf('Campioni totali: %d (dt=%.3f s). Spostamento blocco = %.2f m\n', nStep, dt, d);
fprintf('Avanzamento della base durante la spinta: %.2f m (spinta oltre la portata del braccio)\n', d);

% ------------------------------------------------------------------
% CALCOLI SULLA FORZA lungo la traiettoria
%    tau = G(q) + Jv^T F ;  verifica inversa F_rec = (Jv^T)^+ (tau - G)
% ------------------------------------------------------------------
TAU = zeros(arm.n, nStep);
Frec = zeros(1, nStep);        % forza ricostruita (componente x)
for i = 1:nStep
    F_ee = Fmag(i) * objects.push.dir;
    TAU(:,i) = endEffectorForceToTorque(arm, Q(:,i), F_ee, true);
    Fv = torqueToEndEffectorForce(arm, Q(:,i), TAU(:,i), true);
    Frec(i) = Fv(1);
end
fprintf('Verifica dualita'' forza<->coppia: err max |F_rec - F| = %.2e N\n', ...
    max(abs(Frec - Fmag)));
fprintf('Coppia massima ai giunti durante la spinta: %.2f Nm\n', max(abs(TAU(:))));

% ------------------------------------------------------------------
% ANIMAZIONE 3D
% ------------------------------------------------------------------
figure('Name','Task 5 - Spinta con forza controllata','Color','w', ...
       'Position',[100 100 900 680]);
setupFigurePush(objects);

blockC = block.center0;
Tee = forwardKinematicsWorld(robot, QB(:,1), Q(:,1));
hScene = drawPushScene(objects, blockC, [0;0;0], Tee(1:3,4));
hRobot = drawRobot(robot, QB(:,1), Q(:,1));

for i = 1:nStep
    hRobot = drawRobot(robot, QB(:,i), Q(:,i), hRobot);
    Tee = forwardKinematicsWorld(robot, QB(:,i), Q(:,i));
    blockC = block.center0 + [xB(i);0;0];
    Fvec = Fmag(i) * objects.push.dir;
    hScene = drawPushScene(objects, blockC, Fvec, Tee(1:3,4), hScene);
    drawnow; pause(dt*0.5);
end
fprintf('Task completato.\n');

% ------------------------------------------------------------------
% GRAFICI
% ------------------------------------------------------------------
plotResultsPush(TIME, Fmag, TAU, xB, QB(1,:), Frec, Fs, Fk);

end

% ======================================================================
function ensurePath()
if exist('createPushScene','file')==2 && ...
   exist('endEffectorForceToTorque','file')==2 && exist('frictionForces','file')==2
    return;
end
thisFile = mfilename('fullpath');
root = fileparts(fileparts(thisFile));
run(fullfile(root,'startup_project.m'));
end

% ======================================================================
function plotResultsPush(TIME, Fmag, TAU, xB, baseX, Frec, Fs, Fk)
figure('Name','Task 5 - Forze e coppie','Color','w','Position',[1010 100 700 720]);

subplot(3,1,1);
plot(TIME, Fmag, 'LineWidth', 1.8); hold on;
plot(TIME, Frec, 'r--', 'LineWidth', 1.2);
yline(Fs, ':', 'F_s (spunto)', 'LabelHorizontalAlignment','left');
yline(Fk, ':', 'F_k (dinamico)', 'LabelHorizontalAlignment','left');
grid on; ylabel('F [N]');
title('Forza esercitata dall''EE: comandata vs ricostruita da \tau');
legend('F comandata','F ricostruita (J^T)','Location','best');

subplot(3,1,2);
plot(TIME, TAU', 'LineWidth', 1.5); grid on;
ylabel('\tau [Nm]');
title('Coppie di giunto  (\tau = G(q) + J_v^T F)');
legend('\tau_1','\tau_2','\tau_3','Location','best');

subplot(3,1,3);
plot(TIME, xB*100, 'LineWidth', 1.8); hold on;
plot(TIME, baseX*100, '--', 'LineWidth', 1.8);
grid on; xlabel('t [s]'); ylabel('spostamento [cm]');
title('Spostamento del blocco e avanzamento della base');
legend('blocco','base','Location','best');

end
