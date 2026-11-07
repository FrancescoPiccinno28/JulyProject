function task4_catchBall()
% Task 4: cattura al volo di una palla in spazio aperto.

% traiettoria del lancio nota al robot

% moto cinematico


ensurePath();

fprintf('\n===== TASK 4: CATTURA AL VOLO (intercettazione) =====\n');

% ------------------------------------------------------------------
% MODELLI
% ------------------------------------------------------------------
robot   = createRobotModel(); 
objects = createProjectileScene();
arm     = robot.arm;

% ------------------------------------------------------------------
% PIANIFICAZIONE DELL'INTERCETTAZIONE
% ------------------------------------------------------------------
sol = planInterception(objects, robot);
if ~sol.feasible
    error('task4:noCatch', ['Intercettazione non fattibile: la palla ' ...
        'non passa in una zona raggiungibile in tempo.']);
end
fprintf('Palla: volo di %.2f s. Intercettazione a t=%.2f s\n', sol.tLand, sol.tCatch);
fprintf('Punto di cattura = [%.2f %.2f %.2f] m\n', sol.Pcatch);
fprintf('Base: da [%.2f %.2f] a [%.2f %.2f], %.2f m (arriva con margine)\n', ...
    robot.base.q0(1:2), sol.baseCatch(1:2), ...
    norm(sol.baseCatch(1:2)-robot.base.q0(1:2)));

% ------------------------------------------------------------------
% TIMELINE SINCRONIZZATA
%    Fase 1 [0, tCatch]: all'istante tCatch l'EE e' sul punto di cattura = posizione palla.
%    Fase 2 [tCatch, tEnd]: palla afferrata; braccio qCatch->qRest per
%      "assorbire" e riportare la palla; base ferma.
% ------------------------------------------------------------------
dt = 0.02;
tCatch = sol.tCatch;
tSettle = 1.2;                    % tempo per assorbire/riportare la palla

qb_start = robot.base.q0;
qHome = robot.q0.arm;
qCatch = sol.qCatch;
qRest  = [0; pi/4; -pi/2];        % posa di riposo del braccio

% Fase 1: avvicinamento sincronizzato (base e braccio)
t1 = 0:dt:tCatch;
[QB1, ~, ~] = quinticTrajectory(qb_start, sol.baseCatch, tCatch, t1);
[QA1, ~, ~] = quinticTrajectory(qHome, qCatch, tCatch, t1);

% Fase 2: presa e ritorno a riposo (base ferma)
t2 = dt:dt:tSettle;
[QA2, ~, ~] = quinticTrajectory(qCatch, qRest, tSettle, t2);
QB2 = repmat(sol.baseCatch, 1, numel(t2));

QB = [QB1, QB2];
QA = [QA1, QA2];
TIME = [t1, tCatch + t2];
nStep = size(QA, 2);
idxCatch = numel(t1);            % indice del campione di cattura

% ------------------------------------------------------------------
% 4) MOVIMENTO PALLA
%    Prima della cattura: proiettile. Dopo: segue l'end-effector.
% ------------------------------------------------------------------
ballPosAll = zeros(3, nStep);
for i = 1:nStep
    if i < idxCatch
        ballPosAll(:,i) = ballTrajectory(objects.ball, TIME(i));
    else
        T = forwardKinematicsWorld(robot, QB(:,i), QA(:,i));
        ballPosAll(:,i) = T(1:3,4);   % palla tenuta dall'EE
    end
end

% ------------------------------------------------------------------
% DINAMICA INVERSA (coppie del braccio, solo analisi)
% ------------------------------------------------------------------
QD = gradientCols(QA, dt);
QDD = gradientCols(QD, dt);
TAU = zeros(arm.n, nStep);
for i = 1:nStep
    TAU(:,i) = inverseDynamics(arm, QA(:,i), QD(:,i), QDD(:,i));
end
fprintf('Coppie di giunto calcolate (dinamica inversa Lagrangiana).\n');

% Errore di cattura (EE vs palla nell'istante di presa)
Tc = forwardKinematicsWorld(robot, QB(:,idxCatch), QA(:,idxCatch));
fprintf('Errore di cattura (EE vs palla): %.2e m\n', ...
    norm(Tc(1:3,4) - sol.Pcatch));

% ------------------------------------------------------------------
% ANIMAZIONE 3D
% ------------------------------------------------------------------
figure('Name','Task 4 - Cattura al volo','Color','w','Position',[100 100 950 720]);
setupFigureProjectile(objects);

hScene = drawProjectileScene(objects, ballPosAll(:,1), sol);
hRobot = drawRobot(robot, QB(:,1), QA(:,1));

for i = 1:nStep
    hRobot = drawRobot(robot, QB(:,i), QA(:,i), hRobot);
    hScene = drawProjectileScene(objects, ballPosAll(:,i), sol, hScene);
    if i == idxCatch
        title('Task 4 - PRESA!','Color',[0 0.5 0]);
    end
    drawnow;
    pause(dt*0.6);
end
fprintf('Palla catturata e riportata a riposo. Task completato.\n');

% ------------------------------------------------------------------
% GRAFICI
% ------------------------------------------------------------------
plotResultsCatch(TIME, QA, TAU, ballPosAll, tCatch);

end

% ======================================================================
function D = gradientCols(X, dt)
n = size(X,1);
D = zeros(size(X));
for r = 1:n
    D(r,:) = gradient(X(r,:), dt);
end
end

% ======================================================================
function ensurePath()
if exist('createProjectileScene','file')==2 && ...
   exist('planInterception','file')==2 && exist('ballTrajectory','file')==2
    return;
end
thisFile = mfilename('fullpath');
root = fileparts(fileparts(thisFile));
run(fullfile(root, 'startup_project.m'));
end

% ======================================================================
function plotResultsCatch(TIME, QA, TAU, ballPos, tCatch)
figure('Name','Task 4 - Andamenti','Color','w','Position',[1060 100 680 720]);

subplot(3,1,1);
plot(TIME, QA', 'LineWidth', 1.5); grid on; hold on;
yl = ylim; plot([tCatch tCatch], yl, 'k--');
ylabel('q [rad]'); title('Giunti braccio (linea: istante di cattura)');
legend('q_1','q_2','q_3','Location','best');

subplot(3,1,2);
plot(TIME, TAU', 'LineWidth', 1.5); grid on; hold on;
yl = ylim; plot([tCatch tCatch], yl, 'k--');
ylabel('\tau [Nm]'); title('Coppie di giunto (dinamica inversa)');

subplot(3,1,3);
plot(TIME, ballPos(1,:), 'LineWidth', 1.5); hold on;
plot(TIME, ballPos(2,:), 'LineWidth', 1.5);
plot(TIME, ballPos(3,:), 'LineWidth', 1.5);
yl = ylim; plot([tCatch tCatch], yl, 'k--');
grid on; xlabel('t [s]');
title('Posizione della palla (proiettile, poi tenuta dall''EE)');
legend('x [m]','y [m]','z [m]','Location','best');

end
