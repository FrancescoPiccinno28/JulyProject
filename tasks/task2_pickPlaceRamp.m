function task2_pickPlaceRamp()
% Task 2: pick & place con dislivello
%
% moto puramente cinematico
%
% Per la salita, la base ha bisogno di 6 componenti: [x; y; z; roll; pitch; yaw]
% durante la salita la posizione del braccio è voluta per evitare le collisioni

ensurePath();

fprintf('\n===== TASK 2: PICK & PLACE con dislivello (rampa) =====\n');

% ------------------------------------------------------------------
% MODELLI
% ------------------------------------------------------------------
robot   = createRobotModel();
objects = createRampScene();
arm     = robot.arm;

ikopts.tol = 1e-6; ikopts.maxIter = 400;

% ------------------------------------------------------------------
% POSE DELLA BASE (6 componenti): a terra e in cima alla rampa
% ------------------------------------------------------------------
a  = objects.ramp.angle;
x0 = objects.ramp.x0;  x1 = objects.ramp.x1;
zT = objects.ramp.zTop;

% Posa iniziale: a terra vicino al pick, rivolta verso +x (salita)
qb_ground = [0; 0; 0; 0; 0; 0];

% Pose intermedie di salita:
xm = (x0 + x1)/2;                 % metà rampa
zm = (xm - x0)*tan(a);
qb_rampFoot = [x0 - 0.10; 0; 0;        0; 0;   0];   % base  rampa
qb_rampMid  = [xm;        0; zm;       0; -a;  0];   % metà rampa
qb_top      = [1.60;      0; zT;       0; 0;   0];   % ripiano in cima

% La posa di place della base è quella in cima
qb_place = qb_top;

fprintf('Rampa: angolo=%.0f deg, quota sommita zTop=%.3f m\n', ...
    rad2deg(a), zT);
fprintf('Base: terra -> piede -> meta'' rampa -> cima (z: 0 -> %.3f m)\n', zT);

% ------------------------------------------------------------------
% WAYPOINT E CINEMATICA INVERSA
% ------------------------------------------------------------------
wp = pickPlaceWaypoints(objects);

% Fase A (pick, base a terra)
Qpick = zeros(arm.n, 4);
q_guess = robot.q0.arm;
for k = 1:4
    [qk, info] = inverseKinematicsWorld(robot, qb_ground, wp(k).pos, q_guess, ikopts);
    Qpick(:,k) = qk; q_guess = qk;
    fprintf('  [A] WP %-10s conv=%d err=%.2e m\n', wp(k).name, info.converged, info.err);
end
q_carry = Qpick(:,4);

% Fase C (place, base in cima)
Qplace = zeros(arm.n, 3);
q_guess = q_carry;
for j = 1:3
    [qk, info] = inverseKinematicsWorld(robot, qb_place, wp(4+j).pos, q_guess, ikopts);
    Qplace(:,j) = qk; q_guess = qk;
    fprintf('  [C] WP %-10s conv=%d err=%.2e m\n', wp(4+j).name, info.converged, info.err);
end

% Dirante il trasporto il braccio è raccolto per evitare collisioni
q_transport = [0; 1.5; -0.4];

% ------------------------------------------------------------------
% TIMELINE COMPLETA
%    1 pick (base a terra)
%    2 ripiegamento braccio in posa di trasporto (a terra)
%    3 salita rampa con braccio raccolto
%    4 ridispiegamento braccio verso il place (in cima)
%    5  place sul piedistallo
% ------------------------------------------------------------------
dt      = 0.03;
segTArm = 1.2;
segClimb = [1.2, 2.0, 2.0];

tl = struct('Q', [], 'QB', [], 'hold', [], 'TIME', []);
tGlobal = 0;

% pick
for k = 1:3
    holdSeg = wp(k+1).holding;
    [tl, tGlobal] = appendArmSeg(tl, Qpick(:,k), Qpick(:,k+1), ...
        qb_ground, holdSeg, segTArm, dt, tGlobal);
end

%  ripiega il braccio nella posa di trasporto
[tl, tGlobal] = appendArmSeg(tl, q_carry, q_transport, ...
    qb_ground, true, segTArm, dt, tGlobal);

% salita della rampa con braccio raccolto
Wp = [qb_ground, qb_rampFoot, qb_rampMid, qb_top];
[tl, tGlobal] = appendBaseClimb(tl, q_transport, Wp, segClimb, dt, true, tGlobal);

% ridispiega il braccio dal trasporto al primo waypoint di
% place
[tl, tGlobal] = appendArmSeg(tl, q_transport, Qplace(:,1), ...
    qb_place, true, segTArm, dt, tGlobal);

% place (base in cima)
Qc = Qplace;
holdC = [wp(6).holding, wp(7).holding];   % PLACE_APP->PLACE, PLACE->PLACE_RET
for k = 1:2
    [tl, tGlobal] = appendArmSeg(tl, Qc(:,k), Qc(:,k+1), ...
        qb_place, holdC(k), segTArm, dt, tGlobal);
end

nStep = size(tl.Q, 2);
fprintf('Campioni totali di traiettoria: %d (dt=%.3f s)\n', nStep, dt);

% ------------------------------------------------------------------
% DINAMICA INVERSA (coppie del braccio, come in task1 - solo analisi)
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
figure('Name', 'Task 2 - Pick & Place con dislivello', 'Color', 'w', ...
       'Position', [100 100 900 700]);
setupFigureRamp(objects);

cubePos = objects.pickPose;
hScene = drawRampScene(objects, cubePos);
hRobot = drawRobot(robot, tl.QB(:,1), tl.Q(:,1));

for i = 1:nStep
    hRobot = drawRobot(robot, tl.QB(:,i), tl.Q(:,i), hRobot);
    if tl.hold(i)
        cubePos = hRobot.T_ee(1:3, 4);
    end
    hScene = drawRampScene(objects, cubePos, hScene);
    drawnow;
    pause(dt*0.5);
end
fprintf('Task completato.\n');

% ------------------------------------------------------------------
% 7) GRAFICI
% ------------------------------------------------------------------
plotResultsRamp(tl.TIME, tl.Q, TAU, tl.QB);

end

% ======================================================================
function [tl, tEnd] = appendArmSeg(tl, qa, qb_arm, qbase, holdSeg, ...
    segT, dt, tStart)
% Segmento in cui si muove il braccio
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
function [tl, tEnd] = appendBaseClimb(tl, q_arm, Wp, segT, dt, holdSeg, tStart)
% Segmento in cui la base sale la rampa attraverso i
% waypoint Wp (braccio fermo in q_arm).
[QB, t] = baseWaypointTrajectory(Wp, segT, dt);
m = size(QB, 2);
tl.Q    = [tl.Q,    repmat(q_arm(:), 1, m)];
tl.QB   = [tl.QB,   QB];
tl.hold = [tl.hold, repmat(logical(holdSeg), 1, m)];
tl.TIME = [tl.TIME, tStart + t];
tEnd = tStart + t(end);
end

% ======================================================================
function D = gradientCols(X, dt)
% Derivata numerica colonna per colonna (differenze
% centrate), usata per ricavare velocita'/accelerazioni dal profilo di
% posizione ai fini della sola dinamica inversa (analisi).
n = size(X, 1);
D = zeros(size(X));
for r = 1:n
    D(r, :) = gradient(X(r, :), dt);
end
end

% ======================================================================
function ensurePath()
if exist('createRobotModel', 'file') == 2 && ...
   exist('createRampScene', 'file') == 2 && ...
   exist('basePoseToRT', 'file') == 2
    return;
end
thisFile = mfilename('fullpath');
taskDir = fileparts(thisFile);
root = fileparts(taskDir);
run(fullfile(root, 'startup_project.m'));
end

% ======================================================================
function plotResultsRamp(TIME, Q, TAU, QB)
% Giunti, coppie e stato della base (con quota z).
figure('Name', 'Task 2 - Andamenti', 'Color', 'w', ...
       'Position', [1010 100 700 720]);

subplot(3,1,1);
plot(TIME, Q', 'LineWidth', 1.5); grid on;
ylabel('q [rad]'); title('Posizioni di giunto (braccio)');
legend('q_1','q_2','q_3', 'Location', 'best');

subplot(3,1,2);
plot(TIME, TAU', 'LineWidth', 1.5); grid on;
ylabel('\tau [Nm]'); title('Coppie di giunto (dinamica inversa)');

subplot(3,1,3);
plot(TIME, QB(1,:), 'LineWidth', 1.5); hold on;
plot(TIME, QB(3,:), 'LineWidth', 1.5);
plot(TIME, rad2deg(QB(5,:))/100, '--', 'LineWidth', 1.5);
grid on; xlabel('t [s]');
title('Stato base mobile (salita rampa)');
legend('x [m]', 'z [m]', 'pitch [deg/100]', 'Location', 'best');

end
