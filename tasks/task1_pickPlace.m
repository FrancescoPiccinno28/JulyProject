function task1_pickPlace()
% Task 1: pick & place di un cubo con robot mobile
% manipolatore a 3DOF
%
% La posizione di place è fuori dalla portata del braccio
% per forzare un movimento della base.
%
ensurePath();

fprintf('\n===== TASK 1: PICK & PLACE (base mobile) =====\n');

% Caricamento modelli

robot   = createRobotModel();
objects = createObjects();
arm     = robot.arm;

ikopts.tol = 1e-6; ikopts.maxIter = 300;

% Pose della base: iniziale e target (vicino al place)
qb_start = robot.base.q0;              % [0;0;0], vicino al pick

% Distanza a cui fermare la base rispetto al punto di place: scelta
% entro la portata del braccio (< L1+L2).
standoff = 0.45;
qb_place = planBasePose(objects.placePose(1:2), qb_start(1:2), standoff);

fprintf('Posa base iniziale : [x=%.2f y=%.2f th=%.1f deg]\n', ...
    qb_start(1), qb_start(2), rad2deg(qb_start(3)));
fprintf('Posa base al place : [x=%.2f y=%.2f th=%.1f deg]\n', ...
    qb_place(1), qb_place(2), rad2deg(qb_place(3)));

% --- Dimostrazione: il place non è raggiungibile dalla posa iniziale
[~, infoUnreach] = inverseKinematicsWorld(robot, qb_start, ...
    objects.placePose, robot.q0.arm, ikopts);
fprintf(['Verifica portata: place dalla posa iniziale -> ' ...
    'conv=%d, errore residuo=%.3f m (fuori portata) => la base deve muoversi.\n'], ...
    infoUnreach.converged, infoUnreach.err);


% WAYPOINT E CINEMATICA INVERSA (per fase, con la base corretta)
wp = pickPlaceWaypoints(objects);   % HOME,PICK_APP,PICK,PICK_RET,PLACE_APP,PLACE,PLACE_RET

% Fase A (pick): waypoint 1..4 risolti con la base in qb_start
Qpick = zeros(arm.n, 4);
q_guess = robot.q0.arm;
for k = 1:4
    [qk, info] = inverseKinematicsWorld(robot, qb_start, wp(k).pos, q_guess, ikopts);
    Qpick(:,k) = qk; q_guess = qk;
    fprintf('  [A] WP %-10s conv=%d err=%.2e m\n', wp(k).name, info.converged, info.err);
end
q_carry = Qpick(:,4);   % configurazione di trasporto (a fine pick)

% Fase C (place): waypoint 5..7 risolti con la base in qb_place
Qplace = zeros(arm.n, 3);
q_guess = q_carry;
for j = 1:3
    k = 4 + j;
    [qk, info] = inverseKinematicsWorld(robot, qb_place, wp(k).pos, q_guess, ikopts);
    Qplace(:,j) = qk; q_guess = qk;
    fprintf('  [C] WP %-10s conv=%d err=%.2e m\n', wp(k).name, info.converged, info.err);
end

% ------------------------------------------------------------------
%  COSTRUZIONE DELLA TIMELINE COMPLETA
%    Per ogni campione memorizzo: Q (braccio), QD, QDD, QB (base),
%    hold (cubo afferrato o no), TIME.
% ------------------------------------------------------------------
dt       = 0.03;    % passo di campionamento [s]
segTArm  = 1.2;     % durata di un segmento del braccio [s]
segTBase = 3.0;     % durata della roto-traslazione della base [s]

tl = struct('Q', [], 'QD', [], 'QDD', [], 'QB', [], 'hold', [], 'TIME', []);
tGlobal = 0;

% --- FASE A: braccio esegue il pick, base ferma in qb_start ---
for k = 1:3
    holdSeg = wp(k+1).holding;   % afferrato dopo il PICK
    [tl, tGlobal] = appendArmSegment(tl, Qpick(:,k), Qpick(:,k+1), ...
        qb_start, holdSeg, segTArm, dt, tGlobal);
end

% --- FASE B: base si rototrasla, braccio fermo in q_carry, cubo tenuto ---
[tl, tGlobal] = appendBaseSegment(tl, q_carry, qb_start, qb_place, ...
    true, segTBase, dt, tGlobal);

% --- FASE C: braccio esegue il place, base ferma in qb_place ---
% carry -> PLACE_APP (tenuto) -> PLACE (tenuto in discesa) -> PLACE_RET (rilasciato)
Qc = [q_carry, Qplace];               % 4 colonne: carry + 3 waypoint place
holdC = [wp(5).holding, wp(6).holding, wp(7).holding]; % [true, true, false]
for k = 1:3
    [tl, tGlobal] = appendArmSegment(tl, Qc(:,k), Qc(:,k+1), ...
        qb_place, holdC(k), segTArm, dt, tGlobal);
end

nStep = size(tl.Q, 2);
fprintf('Campioni totali di traiettoria: %d (dt=%.3f s)\n', nStep, dt);

% ------------------------------------------------------------------
% DINAMICA INVERSA lungo tutta la traiettoria del braccio
% ------------------------------------------------------------------
TAU = zeros(arm.n, nStep);   %usato solo per grafici
for i = 1:nStep
    TAU(:,i) = inverseDynamics(arm, tl.Q(:,i), tl.QD(:,i), tl.QDD(:,i));
end
fprintf('Coppie di giunto calcolate (dinamica inversa Lagrangiana).\n');

% ------------------------------------------------------------------
% ANIMAZIONE
% ------------------------------------------------------------------
figure('Name', 'Task 1 - Pick & Place (base mobile)', 'Color', 'w', ...
       'Position', [100 100 850 700]);
setupFigure(objects);

cubePos = objects.pickPose;
hScene = drawScene(objects, cubePos);
hRobot = drawRobot(robot, tl.QB(:,1), tl.Q(:,1));

for i = 1:nStep
    hRobot = drawRobot(robot, tl.QB(:,i), tl.Q(:,i), hRobot);
    if tl.hold(i)
        cubePos = hRobot.T_ee(1:3, 4);   % il cubo segue l'end-effector
    end
    hScene = drawScene(objects, cubePos, hScene);
    drawnow;
    pause(dt*0.5);
end
fprintf('Task completato.\n');

% ------------------------------------------------------------------
%  GRAFICI DI SUPPORTO
% ------------------------------------------------------------------
plotResults(tl.TIME, tl.Q, tl.QD, TAU, tl.QB);

end

% ======================================================================
function [tl, tEnd] = appendArmSegment(tl, qa, qb_arm, qbase, ...
    holdSeg, segT, dt, tStart)
% Aggiunge alla timeline un segmento in cui si muove il
% braccio (da qa a qb_arm) con la base ferma in qbase.
t = 0:dt:segT;
[Qs, QDs, QDDs] = quinticTrajectory(qa, qb_arm, segT, t);
m = numel(t);

tl.Q    = [tl.Q,    Qs];
tl.QD   = [tl.QD,   QDs];
tl.QDD  = [tl.QDD,  QDDs];
tl.QB   = [tl.QB,   repmat(qbase(:), 1, m)];
tl.hold = [tl.hold, repmat(logical(holdSeg), 1, m)];
tl.TIME = [tl.TIME, tStart + t];
tEnd = tStart + segT;
end

% ======================================================================
function [tl, tEnd] = appendBaseSegment(tl, q_arm, qb0, qbf, ...
    holdSeg, segT, dt, tStart)
% Aggiunge alla timeline un segmento in cui si muove la
% BASE (roto-traslazione da qb0 a qbf) con il braccio fermo in q_arm.
[QB, ~, t] = baseRotoTranslation(qb0, qbf, segT, dt);
m = numel(t);

tl.Q    = [tl.Q,    repmat(q_arm(:), 1, m)];
tl.QD   = [tl.QD,   zeros(numel(q_arm), m)];   % braccio fermo
tl.QDD  = [tl.QDD,  zeros(numel(q_arm), m)];
tl.QB   = [tl.QB,   QB];
tl.hold = [tl.hold, repmat(logical(holdSeg), 1, m)];
tl.TIME = [tl.TIME, tStart + t];
tEnd = tStart + segT;
end

% ======================================================================
function ensurePath()
% Configura il path del progetto se necessario.
if exist('createRobotModel', 'file') == 2 && ...
   exist('forwardKinematics', 'file') == 2 && ...
   exist('planBasePose', 'file') == 2
    return;
end
thisFile = mfilename('fullpath');
taskDir = fileparts(thisFile);
root = fileparts(taskDir);
run(fullfile(root, 'startup_project.m'));
end

% ======================================================================
function plotResults(TIME, Q, QD, TAU, QB)
% Grafici di giunti, coppie e traiettoria della base.
figure('Name', 'Task 1 - Andamenti', 'Color', 'w', ...
       'Position', [960 100 680 700]);

subplot(4,1,1);
plot(TIME, Q', 'LineWidth', 1.5); grid on;
ylabel('q [rad]'); title('Posizioni di giunto (braccio)');
legend('q_1','q_2','q_3', 'Location', 'best');

subplot(4,1,2);
plot(TIME, QD', 'LineWidth', 1.5); grid on;
ylabel('$\dot{q}$ [rad/s]', 'Interpreter', 'latex');
title('Velocita'' di giunto');

subplot(4,1,3);
plot(TIME, TAU', 'LineWidth', 1.5); grid on;
ylabel('\tau [Nm]'); title('Coppie di giunto (dinamica inversa)');

subplot(4,1,4);
plot(TIME, QB(1,:), 'LineWidth', 1.5); hold on;
plot(TIME, QB(2,:), 'LineWidth', 1.5);
plot(TIME, rad2deg(QB(3,:))/100, '--', 'LineWidth', 1.5);
grid on; xlabel('t [s]');
title('Stato base mobile');
legend('x [m]', 'y [m]', '\theta [deg/100]', 'Location', 'best');

end
