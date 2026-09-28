function task1_pickPlaceTorque()
% Task 1b: variante dove il moto è generato dalle coppie
%

ensurePath();

fprintf('\n===== TASK 1 (TORQUE): PICK & PLACE controllato a coppia =====\n');

% ------------------------------------------------------------------
%  MODELLI
% ------------------------------------------------------------------
robot   = createRobotModel();
objects = createObjects();
arm     = robot.arm;

ikopts.tol = 1e-6; ikopts.maxIter = 300;

% ------------------------------------------------------------------
% POSE DELLA BASE
% ------------------------------------------------------------------
qb_start = robot.base.q0;
standoff = 0.45;
qb_place = planBasePose(objects.placePose(1:2), qb_start(1:2), standoff);

fprintf('Posa base iniziale : [x=%.2f y=%.2f th=%.1f deg]\n', ...
    qb_start(1), qb_start(2), rad2deg(qb_start(3)));
fprintf('Posa base al place : [x=%.2f y=%.2f th=%.1f deg]\n', ...
    qb_place(1), qb_place(2), rad2deg(qb_place(3)));

% ------------------------------------------------------------------
% CINEMATICA INVERSA SUI WAYPOINT (riferimento)
% ------------------------------------------------------------------
wp = pickPlaceWaypoints(objects);

Qpick = zeros(arm.n, 4);
q_guess = robot.q0.arm;
for k = 1:4
    [qk, ~] = inverseKinematicsWorld(robot, qb_start, wp(k).pos, q_guess, ikopts);
    Qpick(:,k) = qk; q_guess = qk;
end
q_carry = Qpick(:,4);

Qplace = zeros(arm.n, 3);
q_guess = q_carry;
for j = 1:3
    [qk, ~] = inverseKinematicsWorld(robot, qb_place, wp(4+j).pos, q_guess, ikopts);
    Qplace(:,j) = qk; q_guess = qk;
end

% ------------------------------------------------------------------
% TIMELINE DI RIFERIMENTO (posizioni/velocità/accelerazioni)
% ------------------------------------------------------------------
dt       = 0.02;
segTArm  = 1.2;
segTBase = 3.0;

tl = struct('Qref', [], 'QDref', [], 'QDDref', [], 'QB', [], ...
            'hold', [], 'TIME', []);
tGlobal = 0;

% 1) pick
for k = 1:3
    holdSeg = wp(k+1).holding;
    [tl, tGlobal] = appendArmRef(tl, Qpick(:,k), Qpick(:,k+1), ...
        qb_start, holdSeg, segTArm, dt, tGlobal);
end

% 2): la base si muove, braccio fermo in q_carry
[tl, tGlobal] = appendBaseRef(tl, q_carry, qb_start, qb_place, ...
    true, segTBase, dt, tGlobal);

% 3) place
Qc = [q_carry, Qplace];
holdC = [wp(5).holding, wp(6).holding, wp(7).holding];
for k = 1:3
    [tl, tGlobal] = appendArmRef(tl, Qc(:,k), Qc(:,k+1), ...
        qb_place, holdC(k), segTArm, dt, tGlobal);
end

nStep = size(tl.Qref, 2);
fprintf('Campioni di riferimento: %d (dt=%.3f s)\n', nStep, dt);

% ------------------------------------------------------------------
% SIMULAZIONE DINAMICA CON CONTROLLO A COPPIA
% ------------------------------------------------------------------
% Guadagni: dinamica dell'errore critica (wn = 20 rad/s, zeta = 1)
wn = 20;
Kp = wn^2;      % = 400
Kd = 2*wn;      % = 40

[Qsim, ~, TAU, siminfo] = simulateArmTracking(arm, ...
    tl.Qref, tl.QDref, tl.QDDref, dt, Kp, Kd);

fprintf('Controllo a coppia: Kp=%.0f, Kd=%.0f\n', Kp, Kd);
fprintf('Errore di inseguimento max: pos=%.2e rad, vel=%.2e rad/s\n', ...
    siminfo.maxPosErr, siminfo.maxVelErr);

% ------------------------------------------------------------------
% ANIMAZIONE 3D
% ------------------------------------------------------------------
figure('Name', 'Task 1 (torque) - Pick & Place', 'Color', 'w', ...
       'Position', [100 100 850 700]);
setupFigure(objects);

cubePos = objects.pickPose;
hScene = drawScene(objects, cubePos);
hRobot = drawRobot(robot, tl.QB(:,1), Qsim(:,1));

for i = 1:nStep
    hRobot = drawRobot(robot, tl.QB(:,i), Qsim(:,i), hRobot);
    if tl.hold(i)
        cubePos = hRobot.T_ee(1:3, 4);
    end
    hScene = drawScene(objects, cubePos, hScene);
    drawnow;
    pause(dt*0.5);
end
fprintf('Task completato.\n');

% ------------------------------------------------------------------
% GRAFICI: riferimento vs simulato, coppie, errore
% ------------------------------------------------------------------
plotResultsTorque(tl.TIME, tl.Qref, Qsim, TAU, tl.QB);

end

% ======================================================================
function [tl, tEnd] = appendArmRef(tl, qa, qb_arm, qbase, holdSeg, ...
    segT, dt, tStart)
% Segmento di RIFERIMENTO in cui si muove il braccio.
t = 0:dt:segT;
%genera la traiettoria
[Qs, QDs, QDDs] = quinticTrajectory(qa, qb_arm, segT, t);
m = numel(t);
tl.Qref   = [tl.Qref,   Qs];
tl.QDref  = [tl.QDref,  QDs];
tl.QDDref = [tl.QDDref, QDDs];
tl.QB     = [tl.QB,     repmat(qbase(:), 1, m)];
tl.hold   = [tl.hold,   repmat(logical(holdSeg), 1, m)];
tl.TIME   = [tl.TIME,   tStart + t];
tEnd = tStart + segT;
end

% ======================================================================
function [tl, tEnd] = appendBaseRef(tl, q_arm, qb0, qbf, holdSeg, ...
    segT, dt, tStart)
% Segmento di RIFERIMENTO in cui si muove la base (il
% braccio resta fermo in q_arm).
[QB, ~, t] = baseRotoTranslation(qb0, qbf, segT, dt);
m = numel(t);
tl.Qref   = [tl.Qref,   repmat(q_arm(:), 1, m)];
tl.QDref  = [tl.QDref,  zeros(numel(q_arm), m)];
tl.QDDref = [tl.QDDref, zeros(numel(q_arm), m)];
tl.QB     = [tl.QB,     QB];
tl.hold   = [tl.hold,   repmat(logical(holdSeg), 1, m)];
tl.TIME   = [tl.TIME,   tStart + t];
tEnd = tStart + segT;
end

% ======================================================================
function ensurePath()
if exist('createRobotModel', 'file') == 2 && ...
   exist('simulateArmTracking', 'file') == 2 && ...
   exist('computedTorqueControl', 'file') == 2
    return;
end
thisFile = mfilename('fullpath');
taskDir = fileparts(thisFile);
root = fileparts(taskDir);
run(fullfile(root, 'startup_project.m'));
end

% ======================================================================
function plotResultsTorque(TIME, Qref, Qsim, TAU, QB)
% Riferimento vs simulato, coppie applicate, errore
figure('Name', 'Task 1 (torque) - Andamenti', 'Color', 'w', ...
       'Position', [960 100 700 760]);

subplot(4,1,1);
plot(TIME, Qref', '--', 'LineWidth', 1.2); hold on;
set(gca, 'ColorOrderIndex', 1);
plot(TIME, Qsim', '-', 'LineWidth', 1.5); grid on;
ylabel('q [rad]');
title('Giunti: riferimento (tratteggiato) vs simulato (pieno)');

subplot(4,1,2);
plot(TIME, TAU', 'LineWidth', 1.5); grid on;
ylabel('\tau [Nm]');
title('Coppie applicate (comando del controllore)');
legend('\tau_1','\tau_2','\tau_3', 'Location', 'best');

subplot(4,1,3);
plot(TIME, (Qref - Qsim)', 'LineWidth', 1.2); grid on;
ylabel('e = q_{ref}-q [rad]');
title('Errore di inseguimento');

subplot(4,1,4);
plot(TIME, QB(1,:), 'LineWidth', 1.5); hold on;
plot(TIME, QB(2,:), 'LineWidth', 1.5);
plot(TIME, rad2deg(QB(3,:))/100, '--', 'LineWidth', 1.5);
grid on; xlabel('t [s]');
title('Stato base mobile');
legend('x [m]', 'y [m]', '\theta [deg/100]', 'Location', 'best');

end
