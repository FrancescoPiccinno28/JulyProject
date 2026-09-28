function task3_pickPlaceObstacles()
% Task 3: pick & place con ostacoli

% moto cinematico
%
% pianificatore A*

ensurePath();

fprintf('\n===== TASK 3: PICK & PLACE con ostacoli (evitamento) =====\n');

% ------------------------------------------------------------------
% MODELLI E SCENA
% ------------------------------------------------------------------
robot   = createRobotModel();
objects = createObstacleScene();
arm     = robot.arm;
ikopts.tol = 1e-6; ikopts.maxIter = 400;

qb_pick  = objects.basePick;    % [x;y;theta]
qb_place = objects.basePlace;

% ------------------------------------------------------------------
% PIANIFICAZIONE DEL PERCORSO DELLA BASE (A*)
% ------------------------------------------------------------------
grid = occupancyGrid(objects);
[Praw, found] = astarPath(grid, qb_pick(1:2)', qb_place(1:2)');
if ~found
    error('task3:noPath', 'Nessun percorso trovato dal pianificatore A*.');
end
Ppath = simplifyPath(grid, Praw);
Wp = pathToBaseWaypoints(Ppath, qb_pick(3), qb_place(3));
fprintf('A*: percorso con %d waypoint (deviazione laterale fino a x=%.2f)\n', ...
    size(Ppath,1), max(Ppath(:,1)));

% ------------------------------------------------------------------
% CINEMATICA INVERSA SUI WAYPOINT DI PICK E PLACE
% ------------------------------------------------------------------
wp = pickPlaceWaypoints(objects);

Qpick = zeros(arm.n, 4);
q_guess = robot.q0.arm;
for k = 1:4
    [qk, info] = inverseKinematicsWorld(robot, qb_pick, wp(k).pos, q_guess, ikopts);
    Qpick(:,k) = qk; q_guess = qk;
    fprintf('  [A] WP %-10s conv=%d err=%.2e m\n', wp(k).name, info.converged, info.err);
end
q_carry = Qpick(:,4);

Qplace = zeros(arm.n, 3);
q_guess = q_carry;
for j = 1:3
    [qk, info] = inverseKinematicsWorld(robot, qb_place, wp(4+j).pos, q_guess, ikopts);
    Qplace(:,j) = qk; q_guess = qk;
    fprintf('  [C] WP %-10s conv=%d err=%.2e m\n', wp(4+j).name, info.converged, info.err);
end

% Posa di trasporto scelta per evitare collisioni
q_transport = [0; 1.00; 2.145];

% ------------------------------------------------------------------
% TIMELINE COMPLETA
% ------------------------------------------------------------------
dt = 0.03;
segTArm = 1.2;

tl = struct('Q', [], 'QB', [], 'hold', [], 'TIME', []);
tGlobal = 0;

% pick (base ferma)
for k = 1:3
    [tl, tGlobal] = appendArmSeg(tl, Qpick(:,k), Qpick(:,k+1), ...
        qb_pick, wp(k+1).holding, segTArm, dt, tGlobal);
end
%  ripiega il braccio in posa di trasporto (base al pick)
[tl, tGlobal] = appendArmSeg(tl, q_carry, q_transport, qb_pick, true, segTArm, dt, tGlobal);

% la base segue il percorso A*
segB = baseSegTimes(Wp, objects.plan.vbase);
[tl, tGlobal] = appendBaseSeg(tl, q_transport, Wp, segB, dt, true, tGlobal);

% ridispiega il braccio verso il place
[tl, tGlobal] = appendArmSeg(tl, q_transport, Qplace(:,1), qb_place, true, segTArm, dt, tGlobal);

% place (base ferma)
holdC = [wp(6).holding, wp(7).holding];
for k = 1:2
    [tl, tGlobal] = appendArmSeg(tl, Qplace(:,k), Qplace(:,k+1), ...
        qb_place, holdC(k), segTArm, dt, tGlobal);
end

nStep = size(tl.Q, 2);
fprintf('Campioni totali di traiettoria: %d (dt=%.3f s)\n', nStep, dt);

% ------------------------------------------------------------------
% VERIFICA CLEARANCE: ostacoli E auto-collisione (tutta la traiettoria)
% ------------------------------------------------------------------
dmin = inf; worstObs = '';
selfMin = inf;
for i = 1:nStep
    [d, hitName] = clearanceRobotObstacles(robot, tl.QB(:,i), tl.Q(:,i), objects);
    if d < dmin, dmin = d; worstObs = hitName; end
    sc = selfCollisionClearance(robot, tl.Q(:,i));
    if sc < selfMin, selfMin = sc; end
end
fprintf('Clearance minima dagli ostacoli: %.3f m (ostacolo piu'' vicino: %s)\n', ...
    dmin, worstObs);
fprintf('Clearance minima di auto-collisione (braccio-telaio): %.3f m\n', selfMin);
if dmin > 0.01 && selfMin > 0.01
    fprintf('==> Percorso PRIVO DI COLLISIONI (ostacoli e auto-collisione).\n');
else
    warning('Possibile contatto (ostacolo o auto-collisione).');
end

% ------------------------------------------------------------------
% DINAMICA INVERSA (coppie, solo analisi come in task1/2)
% ------------------------------------------------------------------
QD = gradientCols(tl.Q, dt);
QDD = gradientCols(QD, dt);
TAU = zeros(arm.n, nStep);
for i = 1:nStep
    TAU(:,i) = inverseDynamics(arm, tl.Q(:,i), QD(:,i), QDD(:,i));
end
fprintf('Coppie di giunto calcolate (dinamica inversa Lagrangiana).\n');

% ------------------------------------------------------------------
% ANIMAZIONE 3D
% ------------------------------------------------------------------
figure('Name','Task 3 - Pick & Place con ostacoli','Color','w', ...
       'Position',[100 100 900 720]);
setupFigureObstacles(objects);

cubePos = objects.pickPose;
hScene = drawObstacleScene(objects, cubePos, Ppath);
hRobot = drawRobot(robot, tl.QB(:,1), tl.Q(:,1));

for i = 1:nStep
    hRobot = drawRobot(robot, tl.QB(:,i), tl.Q(:,i), hRobot);
    if tl.hold(i)
        cubePos = hRobot.T_ee(1:3,4);
    end
    hScene = drawObstacleScene(objects, cubePos, Ppath, hScene);
    drawnow;
    pause(dt*0.5);
end
fprintf('Task completato.\n');

% ------------------------------------------------------------------
% GRAFICI
% ------------------------------------------------------------------
plotResultsObstacles(tl.TIME, tl.Q, TAU, tl.QB);

end

% ======================================================================
function [tl, tEnd] = appendArmSeg(tl, qa, qb_arm, qbase, holdSeg, segT, dt, tStart)
t = 0:dt:segT;
[Qs, ~, ~] = quinticTrajectory(qa, qb_arm, segT, t);
m = numel(t);
tl.Q    = [tl.Q,    Qs];
tl.QB   = [tl.QB,   repmat(qbase(:), 1, m)];
tl.hold = [tl.hold, repmat(logical(holdSeg), 1, m)];
tl.TIME = [tl.TIME, tStart + t];
tEnd = tStart + segT;
end

% ======================================================================
function [tl, tEnd] = appendBaseSeg(tl, q_arm, Wp, segT, dt, holdSeg, tStart)
[QB, t] = baseWaypointTrajectory(Wp, segT, dt);
m = size(QB, 2);
tl.Q    = [tl.Q,    repmat(q_arm(:), 1, m)];
tl.QB   = [tl.QB,   QB];
tl.hold = [tl.hold, repmat(logical(holdSeg), 1, m)];
tl.TIME = [tl.TIME, tStart + t];
tEnd = tStart + t(end);
end

% ======================================================================
function segT = baseSegTimes(Wp, vbase)
% calcola la durata tmeporale di ogni segmento tra i vari waypoint,
% garantendo che la base si muova a una velocità quasi costante (senza scatti)
K = size(Wp, 2);
segT = zeros(1, K-1);
for k = 1:K-1
    d = hypot(Wp(1,k+1)-Wp(1,k), Wp(2,k+1)-Wp(2,k));
    segT(k) = max(0.8, d / vbase);
end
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
if exist('createObstacleScene','file')==2 && ...
   exist('astarPath','file')==2 && exist('basePoseToRT','file')==2
    return;
end
thisFile = mfilename('fullpath');
root = fileparts(fileparts(thisFile));
run(fullfile(root, 'startup_project.m'));
end

% ======================================================================
function plotResultsObstacles(TIME, Q, TAU, QB)
figure('Name','Task 3 - Andamenti','Color','w','Position',[1010 100 700 720]);

subplot(3,1,1);
plot(TIME, Q', 'LineWidth', 1.5); grid on;
ylabel('q [rad]'); title('Posizioni di giunto (braccio)');
legend('q_1','q_2','q_3','Location','best');

subplot(3,1,2);
plot(TIME, TAU', 'LineWidth', 1.5); grid on;
ylabel('\tau [Nm]'); title('Coppie di giunto (dinamica inversa)');

subplot(3,1,3);
plot(TIME, QB(1,:), 'LineWidth', 1.5); hold on;
plot(TIME, QB(2,:), 'LineWidth', 1.5);
plot(TIME, rad2deg(QB(3,:))/100, '--', 'LineWidth', 1.5);
grid on; xlabel('t [s]');
title('Stato base mobile (percorso di aggiramento)');
legend('x [m]','y [m]','\theta [deg/100]','Location','best');

end
