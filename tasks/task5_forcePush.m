function task5_forcePush()
% Task 5: il robot SPINGE un blocco con FORZA CONTROLLATA.
%
% Il contatto e' ELASTICO (Fc = Ke*penetrazione) e la forza di contatto
% e' regolata in RETROAZIONE da un anello di forza integrale
% (xee_dot = ki*(Fdes-Fc)): la forza RISULTA dalla simulazione, non e'
% imposta. Il blocco si muove secondo Newton + attrito di Coulomb (con
% spunto statico Fs e dinamico Fk). Le coppie ai giunti seguono dalla
% statica tau = G(q) + Jv(q)^T*Fc.

ensurePath();
fprintf('\n===== TASK 5: SPINTA A FORZA CONTROLLATA (contatto elastico) =====\n');

robot   = createRobotModel();
objects = createPushScene();
arm     = robot.arm;
qb      = objects.basePose;
block   = objects.block;
dir     = objects.push.dir(:);
zc      = objects.contact0(3);
halfX   = block.size(1)/2;
ikopts.tol=1e-6; ikopts.maxIter=300;

[Fs, Fk] = frictionForces(block);
fprintf('Blocco: m=%.1f kg, mu_s=%.2f, mu_k=%.2f  ->  Fs=%.2f N, Fk=%.2f N\n', ...
    block.mass, block.mu_s, block.mu_k, Fs, Fk);

% ------------------------------------------------------------------
% CAPACITA' DI FORZA (limite di coppia), con gravita' sottratta
%   vincolo per giunto: |G_i + f*(Jv^T d)_i| <= tauLimit
%   f_max = min_i (tauLimit - sign(u_i) G_i)/|u_i|,  u=Jv^T d
% ------------------------------------------------------------------
q_contact = inverseKinematicsWorld(robot, qb, objects.contact0, robot.q0.arm, ikopts);
J = geometricJacobian(arm, q_contact); Jv = J(1:3,:);
[~,~,Gc] = computeDynamicsArm(arm, q_contact, zeros(arm.n,1));
u = Jv'*dir; m = abs(u)>1e-9;
fCap        = min((objects.tauLimit - sign(u(m)).*Gc(m))./abs(u(m)));  % con gravita'
fCap_nog    = objects.tauLimit/max(abs(u));                            % formula vecchia
fprintf('Capacita'' di forza in +x (|tau|<=%.0f Nm): F_max=%.1f N (con gravita''); %.1f N trascurandola\n', ...
    objects.tauLimit, fCap, fCap_nog);
if fCap>Fs, fprintf('=> sufficiente a vincere lo spunto (Fs=%.1f N).\n', Fs);
else,       fprintf('=> INSUFFICIENTE per lo spunto (Fs=%.1f N).\n', Fs); end

% ------------------------------------------------------------------
% SIMULAZIONE CHIUSA: contatto elastico + controllo di forza
% ------------------------------------------------------------------
p = struct('m',block.mass,'mu_s',block.mu_s,'mu_k',block.mu_k,'g',block.g, ...
           'Ke',objects.contact.Ke,'ki',objects.contact.ki,'xface0',objects.contact0(1), ...
           'dt',objects.force.dt,'F1',objects.force.F1,'F2',objects.force.F2, ...
           'Tr',objects.force.Tr,'Th1',objects.force.Th1,'Th2',objects.force.Th2);
sim = simulateForcePush(p);

fprintf('Controllo di forza (Ke=%.0f N/m, ki=%.3f): errore RMS in regolazione = %.3f N\n', ...
    objects.contact.Ke, objects.contact.ki, sim.ferrStatRms);
fprintf('Picco di errore allo spunto (transitorio) = %.2f N\n', sim.ferrMax);
fprintf('Spostamento del blocco (EMERGE dalla dinamica) = %.3f m\n', sim.blockDisp);

% ------------------------------------------------------------------
% COPPIE AI GIUNTI lungo la spinta (sottocampionato)   tau = G + Jv^T Fc
% ------------------------------------------------------------------
N = numel(sim.t); step = max(1, round(0.03/p.dt));   % ~1 frame ogni 30 ms
idx = 1:step:N;
Q = zeros(arm.n, numel(idx)); TAU = zeros(arm.n, numel(idx));
qg = q_contact;
for j = 1:numel(idx)
    i = idx(j);
    Pee = [sim.xee(i); 0; zc];
    [qj, info] = inverseKinematicsWorld(robot, qb, Pee, qg, ikopts);
    if ~info.converged, warning('IK non convergente a xee=%.3f', sim.xee(i)); end
    qg = qj; Q(:,j) = qj;
    TAU(:,j) = endEffectorForceToTorque(arm, qj, sim.Fc(i)*dir, true);
end
fprintf('Coppia massima ai giunti durante la spinta: %.2f Nm\n', max(abs(TAU(:))));

% ------------------------------------------------------------------
% ANIMAZIONE 3D
% ------------------------------------------------------------------
figure('Name','Task 5 - Spinta a forza controllata','Color','w','Position',[100 100 900 680]);
setupFigurePush(objects);
blockC = block.center0;
Tee = forwardKinematicsWorld(robot, qb, Q(:,1));
hScene = drawPushScene(objects, blockC, [0;0;0], Tee(1:3,4));
hRobot = drawRobot(robot, qb, Q(:,1));
for j = 1:numel(idx)
    i = idx(j);
    hRobot = drawRobot(robot, qb, Q(:,j), hRobot);
    Tee = forwardKinematicsWorld(robot, qb, Q(:,j));
    blockC = [sim.xface(i)+halfX; 0; block.center0(3)];
    hScene = drawPushScene(objects, blockC, sim.Fc(i)*dir, Tee(1:3,4), hScene);
    drawnow; pause(0.01);
end
fprintf('Task completato.\n');

% ------------------------------------------------------------------
% GRAFICI
% ------------------------------------------------------------------
plotResultsForce(sim, Fs, Fk, sim.t(idx), TAU);
end

% ======================================================================
function ensurePath()
if exist('createPushScene','file')==2 && exist('simulateForcePush','file')==2 && ...
   exist('frictionForces','file')==2
    return;
end
thisFile = mfilename('fullpath');
root = fileparts(fileparts(thisFile));
run(fullfile(root,'startup_project.m'));
end

% ======================================================================
function plotResultsForce(sim, Fs, Fk, tTau, TAU)
figure('Name','Task 5 - Forza e coppie','Color','w','Position',[1010 90 700 740]);

subplot(4,1,1);
plot(sim.t, sim.Fdes, 'LineWidth',1.8); hold on;
plot(sim.t, sim.Fc, 'r-', 'LineWidth',1.2);
yline(Fs,':','F_s (spunto)','LabelHorizontalAlignment','left');
yline(Fk,':','F_k (dinamico)','LabelHorizontalAlignment','left');
grid on; ylabel('F [N]');
title('Forza: desiderata vs misurata (dal contatto elastico)');
legend('F_{des}','F_{c} (misurata)','Location','best');

subplot(4,1,2);
plot(sim.t, sim.Fdes - sim.Fc, 'LineWidth',1.4); grid on;
ylabel('e_F [N]'); title('Errore di forza (desiderata - misurata)');

subplot(4,1,3);
plot(sim.t, (sim.xface-sim.xface(1))*100, 'LineWidth',1.8); hold on;
plot(sim.t, (sim.xee-sim.xee(1))*100, '--', 'LineWidth',1.4);
grid on; ylabel('spost. [cm]');
title('Spostamento del blocco (emerge) e dell''end-effector');
legend('blocco','EE','Location','best');

subplot(4,1,4);
plot(tTau, TAU', 'LineWidth',1.4); grid on;
xlabel('t [s]'); ylabel('\tau [Nm]');
title('Coppie di giunto  (\tau = G + J_v^T F_c)');
legend('\tau_1','\tau_2','\tau_3','Location','best');
end
