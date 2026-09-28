function task3b_pickPlaceObstaclesRL()
%Variante del Task 3: percorso della base appreso con reinforcement learning
%
% Nella scena si mostrano i vari progressi, fino a quello riuscito

ensurePath();
fprintf('\n===== TASK 3b: PERCORSO APPRESO CON REINFORCEMENT LEARNING =====\n');
% ------------------------------------------------------------------
% MODELLI E SCENA
% ------------------------------------------------------------------
robot   = createRobotModel();
objects = createObstacleScene();
arm     = robot.arm;
ikopts.tol = 1e-6; ikopts.maxIter = 400;
qb_pick  = objects.basePick;
qb_place = objects.basePlace;
% ------------------------------------------------------------------
% APPRENDIMENTO DEL PERCORSO (Q-LEARNING)
% ------------------------------------------------------------------
grid = occupancyGrid(objects);
opts.episodes   = 5000;
opts.alpha      = 0.5;
opts.gamma      = 0.98;
opts.epsMax     = 1.0;
opts.epsMin     = 0.05;
opts.epsDecayEp = 4200;
opts.maxSteps   = 600;
opts.checkpoints= 200:200:5000;
opts.shape      = true;
opts.shapeC     = 0.05;             % poco shaping: apprendimento graduale
opts.logEvery   = 200;
rng(1);
fprintf('Addestramento Q-learning (%d episodi)...\n', opts.episodes);
[~, snaps, ~, hist] = qLearnGrid(grid, qb_pick(1:2)', qb_place(1:2)', opts);
finalSnap = snaps(end);
fprintf('Percorso finale: appreso=%d, %d waypoint\n', finalSnap.success, size(finalSnap.path,1));
% --- Selezione di <=3 iterazioni sbagliate per progresso crescente ---
failed = snaps(~[snaps.success]);
% escludi eventuale finale se fosse tra i falliti
prog = arrayfun(@(s) max(s.path(:,2)), failed);   % quanto a nord arriva
[~, order] = sort(prog, 'ascend');
failed = failed(order);
nf = numel(failed);
if nf <= 3
    sel = 1:nf;
else
    sel = unique(round(linspace(1, nf, 3)));      % basso, medio, alto progresso
end
shown = failed(sel);
fprintf('Iterazioni mostrate (per progresso crescente):\n');
for i=1:numel(shown)
    s=shown(i);
    tag = ternary(max(s.path(:,2))>0.10, 'ha superato il 1o muro ma fallisce', 'bloccato prima del 1o muro');
    fprintf('   ep %5d : %s (maxY=%.2f)\n', s.episode, tag, max(s.path(:,2)));
end
fprintf('   poi la finale (ep %d, corretta)\n', finalSnap.episode);
% ------------------------------------------------------------------
% CINEMATICA: pick, trasporto, place
% ------------------------------------------------------------------
wp = pickPlaceWaypoints(objects);
Qpick = zeros(arm.n,4); qg = robot.q0.arm;
for k = 1:4
    [qk,~] = inverseKinematicsWorld(robot, qb_pick, wp(k).pos, qg, ikopts);
    Qpick(:,k)=qk; qg=qk;
end
q_carry = Qpick(:,4);
q_transport = [0; 1.00; 2.145];
Qplace = zeros(arm.n,3); qg = q_transport;
for j = 1:3
    [qk,~] = inverseKinematicsWorld(robot, qb_place, wp(4+j).pos, qg, ikopts);
    Qplace(:,j)=qk; qg=qk;
end
% ------------------------------------------------------------------
% ANIMAZION
% ------------------------------------------------------------------
dt = 0.03;
fig = figure('Name','Task 3b - Percorso appreso (RL)','Color','w','Position',[100 100 950 760]);
setupFigureObstacles(objects);
hTitle = title('Task 3b - Reinforcement Learning');
cubePos = objects.pickPose;
hScene = drawObstacleScene(objects, cubePos, []);
hRobot = drawRobot(robot, qb_pick, Qpick(:,1));
hPath = [];
% --- pick e ripiegamento in posa di trasporto ---
set(hTitle,'String','Pick del blocco');
[hRobot,hScene,cubePos] = playArm(robot,qb_pick,Qpick(:,1),Qpick(:,2),false,objects,cubePos,hRobot,hScene,dt);
[hRobot,hScene,cubePos] = playArm(robot,qb_pick,Qpick(:,2),Qpick(:,3),false,objects,cubePos,hRobot,hScene,dt);
[hRobot,hScene,cubePos] = playArm(robot,qb_pick,Qpick(:,3),Qpick(:,4),true, objects,cubePos,hRobot,hScene,dt);
[hRobot,hScene,cubePos] = playArm(robot,qb_pick,q_carry,q_transport,true, objects,cubePos,hRobot,hScene,dt);
% --- ITERAZIONI INTERMEDIE  ---
for i = 1:numel(shown)
    s = shown(i);
    
    % Pausa di 2.5 secondi tra una iterazione e l'altra
    autoPause(fig, hTitle, sprintf('Inizio iterazione %d  (%d di %d) in 3 secondi...', ...
        s.episode, i, numel(shown)+1), 3.0);
        
    passed = max(s.path(:,2)) > 0.10;
    if passed
        set(hTitle,'String',sprintf('Iterazione %d — ha superato il 1° muro, ma non arriva', s.episode));
    else
        set(hTitle,'String',sprintf('Iterazione %d — bloccato prima del 1° muro', s.episode));
    end
    hPath = drawPath(hPath, s.path, [0.85 0.1 0.1]);
    [hRobot,hScene,cubePos] = playBase(robot, s.path, q_transport, qb_pick(3), qb_place(3), ...
        objects, hRobot, hScene, dt, 0.9);
    set(hTitle,'String',sprintf('Iterazione %d — tentativo FALLITO', s.episode));
    pause(0.8);
    % reset: la base torna alla partenza per il tentativo successivo
    hRobot = drawRobot(robot, qb_pick, q_transport, hRobot);
    cubePos = getEE(robot, qb_pick, q_transport);
    hScene = drawObstacleScene(objects, cubePos, [], hScene);
end
% --- ITERAZIONE FINALE (corretta) ---
% Pausa automatica prima della finale
autoPause(fig, hTitle, sprintf('Inizio iterazione FINALE (ep %d, corretta) in 3 secondi...', finalSnap.episode), 3.0);
set(hTitle,'String',sprintf('Iterazione finale (%d) — percorso CORRETTO appreso', finalSnap.episode));
hPath = drawPath(hPath, finalSnap.path, [0.1 0.6 0.15]);
[hRobot,hScene,cubePos] = playBase(robot, finalSnap.path, q_transport, qb_pick(3), qb_place(3), ...
    objects, hRobot, hScene, dt, 0.95);
% --- PLACE ---
set(hTitle,'String','Deposito sul target');
[hRobot,hScene,cubePos] = playArm(robot,qb_place,q_transport,Qplace(:,1),true, objects,cubePos,hRobot,hScene,dt);
[hRobot,hScene,cubePos] = playArm(robot,qb_place,Qplace(:,1),Qplace(:,2),true, objects,cubePos,hRobot,hScene,dt);
[hRobot,hScene,cubePos] = playArm(robot,qb_place,Qplace(:,2),Qplace(:,3),false,objects,cubePos,hRobot,hScene,dt);
set(hTitle,'String','Task completato: percorso appreso con RL');
fprintf('Task completato.\n');
plotLearningCurve(hist, 'Task 3b - Curva di apprendimento (RL)');
end

% ======================================================================
function autoPause(fig, hTitle, msg, delaySecs)
% Mostra un messaggio nel titolo e mette in pausa l'esecuzione per delaySecs

if ~ishandle(fig) || strcmp(get(fig,'Visible'),'off')
    return;
end
old = get(hTitle,'String');
set(hTitle,'String',msg, 'Color',[0 0 0.7]);
drawnow;

pause(delaySecs);

if ishandle(fig)
    set(hTitle,'String',old,'Color','k');
end
end

% ======================================================================
function [hRobot,hScene,cubePos] = playArm(robot, qb, qa, qb_arm, holdSeg, ...
    objects, cubePos, hRobot, hScene, dt)
segT = 1.0; t = 0:dt:segT;
[Qs,~,~] = quinticTrajectory(qa, qb_arm, segT, t);
for i = 1:numel(t)
    hRobot = drawRobot(robot, qb, Qs(:,i), hRobot);
    if holdSeg, cubePos = hRobot.T_ee(1:3,4); end
    hScene = drawObstacleScene(objects, cubePos, [], hScene);
    drawnow; pause(dt*0.3);
end
end

% ======================================================================
function [hRobot,hScene,cubePos] = playBase(robot, pathXY, q_arm, ...
    yaw0, yawEnd, objects, hRobot, hScene, dt, speed)
Wp = pathToBaseWaypoints(pathXY, yaw0, yawEnd);
[QB, ~] = sampleWaypointPath(Wp, dt, speed);
cubePos = [0;0;0];
for i = 1:size(QB,2)
    hRobot = drawRobot(robot, QB(:,i), q_arm, hRobot);
    cubePos = hRobot.T_ee(1:3,4);
    hScene = drawObstacleScene(objects, cubePos, [], hScene);
    drawnow; pause(dt*0.3);
end
end

% ======================================================================
function h = drawPath(h, pathXY, color)
if ~isempty(h) && all(isvalid(h)), delete(h); end
h = plot3(pathXY(:,1), pathXY(:,2), 0.01*ones(size(pathXY,1),1), '.-', ...
    'Color', color, 'LineWidth', 2, 'MarkerSize', 9);
end

% ======================================================================
function p = getEE(robot, qb, q)
T = forwardKinematicsWorld(robot, qb, q); p = T(1:3,4);
end

% ======================================================================
function out = ternary(cond, a, b)
if cond, out = a; else, out = b; end
end

% ======================================================================
function ensurePath()
if exist('qLearnGrid','file')==2 && exist('createObstacleScene','file')==2 && ...
   exist('sampleWaypointPath','file')==2
    return;
end
thisFile = mfilename('fullpath');
root = fileparts(fileparts(thisFile));
run(fullfile(root,'startup_project.m'));
end
