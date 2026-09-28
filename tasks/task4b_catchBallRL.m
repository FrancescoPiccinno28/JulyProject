function task4b_catchBallRL()
% Variante del Task 4:spostamento della base è appreso con Reinforcement Learning

%
% La palla e' nota (moto del proiettile); da essa si ricava il punto e
% l'istante di cattura. L'agente impara, per tentativi, a portare la
% base nella posizione da cui il braccio riesce a intercettare la palla
% in tempo. La visualizzazione mostra alcune iterazioni in cui la palla
% NON viene catturata (base fuori posizione) e infine quella corretta.
%
% Interazione: premere SPAZIO per avanzare alla prossima iterazione.
%
% Uso:
%   >> task4b_catchBallRL

ensurePath();
fprintf('\n===== TASK 4b: INTERCETTAZIONE CON SPOSTAMENTO APPRESO (RL) =====\n');

% ------------------------------------------------------------------
% 1) SCENA E BERSAGLIO DI CATTURA
% ------------------------------------------------------------------
robot   = createRobotModel();
objects = createProjectileScene();
sol = planInterception(objects, robot);     % Pcatch, tCatch (target noto)
Pcatch = sol.Pcatch; tCatch = sol.tCatch; tLand = sol.tLand;
vbase  = objects.robot.vbase;
qHome  = robot.q0.arm;
startXY = robot.base.q0(1:2)';
goalXY  = sol.baseCatch(1:2)';              % posizione di cattura da apprendere
fprintf('Palla: volo %.2f s, cattura a t=%.2f s in [%.2f %.2f %.2f]\n', ...
    tLand, tCatch, Pcatch);

% ------------------------------------------------------------------
% APPRENDIMENTO (Q-LEARNING su griglia del piano)
% ------------------------------------------------------------------
res = 0.05;
grid.xs = -0.30:res:1.10;
grid.ys = -0.60:res:0.70;
grid.res = res;
grid.occ = false(numel(grid.ys), numel(grid.xs));   % piano libero

opts.episodes=2000; opts.alpha=0.5; opts.gamma=0.95;
opts.epsMax=1.0; opts.epsMin=0.05; opts.epsDecayEp=1500;
opts.maxSteps=200; opts.checkpoints=[10 30 80 200 500];
opts.shape=false; opts.shapeC=0.0; opts.logEvery=50;

rng(1);
fprintf('Addestramento Q-learning (%d episodi)...\n', opts.episodes);
[~, snaps, ~, hist] = qLearnGrid(grid, startXY, goalXY, opts);
finalSnap = snaps(end);
fprintf('Spostamento finale: appreso=%d, %d waypoint\n', finalSnap.success, size(finalSnap.path,1));

% --- Selezione di <=3 iterazioni fallite per progresso crescente ---
failed = snaps(~[snaps.success]);
if ~isempty(failed)
    reach = [failed.reach];
    [~, ord] = sort(reach, 'descend');     % lontane -> vicine (progresso crescente)
    failed = failed(ord);
    nf = numel(failed);
    if nf<=3, sel=1:nf; else, sel=unique(round(linspace(1,nf,3))); end
    shown = failed(sel);
else
    shown = failed;
end
fprintf('Iterazioni mostrate (mancate, progresso crescente): ');
for i=1:numel(shown), fprintf('ep%d(reach %.2f) ', shown(i).episode, shown(i).reach); end
fprintf('| poi la finale (ep %d)\n', finalSnap.episode);

% ------------------------------------------------------------------
% ANIMAZIONE (con avanzamento da tastiera SPAZIO)
% ------------------------------------------------------------------
dt = 0.03;
Tend = max(tCatch, tLand) + 0.6;
tt = 0:dt:Tend;

fig = figure('Name','Task 4b - Intercettazione (RL)','Color','w','Position',[100 100 940 700]);
setupFigureProjectile(objects);
hTitle = title('Task 4b - Spostamento appreso con RL');
% arco previsto della palla + punto di cattura (riferimenti fissi)
plot3(sol.arc(1,:), sol.arc(2,:), sol.arc(3,:), '--', 'Color',[0.5 0.5 0.5], 'LineWidth',1.2);
plot3(Pcatch(1),Pcatch(2),Pcatch(3), 'p', 'MarkerSize',12, ...
    'MarkerFaceColor',[0.9 0.8 0.1], 'MarkerEdgeColor','k');

hRobot = drawRobot(robot, [startXY 0]', qHome);
hBall  = plot3(sol.arc(1,1), sol.arc(2,1), sol.arc(3,1), 'o', 'MarkerSize',11, ...
    'MarkerFaceColor',[0.9 0.35 0.1], 'MarkerEdgeColor','k');
hPath  = [];

% iterazioni fallite, poi finale
for i = 1:numel(shown)+1
    if i <= numel(shown)
        s = shown(i); caught = false; col=[0.85 0.1 0.1];
        promptSpace(fig, hTitle, sprintf('Premi SPAZIO per l''iterazione %d  (%d di %d)', ...
            s.episode, i, numel(shown)+1));
        set(hTitle,'String',sprintf('Iterazione %d — base fuori posizione', s.episode));
    else
        s = finalSnap; caught = true; col=[0.1 0.6 0.15];
        promptSpace(fig, hTitle, sprintf('Premi SPAZIO per l''iterazione FINALE (ep %d)', s.episode));
        set(hTitle,'String',sprintf('Iterazione finale (%d) — spostamento CORRETTO', s.episode));
    end
    hPath = drawPathLine(hPath, s.path, col);
    [hRobot,hBall] = playAttempt(robot, objects, sol, s.path, caught, ...
        startXY, qHome, vbase, tt, hRobot, hBall);
    if caught
        set(hTitle,'String','PRESA! Palla catturata');
    else
        set(hTitle,'String',sprintf('Iterazione %d — palla NON catturata', s.episode));
        pause(0.4);
        % reset base a inizio per il tentativo successivo
        hRobot = drawRobot(robot, [startXY 0]', qHome, hRobot);
    end
end
fprintf('Task completato.\n');

plotLearningCurve(hist, 'Task 4b - Curva di apprendimento (RL)');

end

% ======================================================================
function [hRobot,hBall] = playAttempt(robot, objects, sol, pathXY, caught, ...
    startXY, qHome, vbase, tt, hRobot, hBall)
% Anima un tentativo: se 'caught' il braccio intercetta la palla, altrimenti questa continua e atterra
Pcatch=sol.Pcatch; tCatch=sol.tCatch; tLand=sol.tLand;
g = objects.ball.g;

% --- base nel tempo (velocita' costante lungo il percorso, poi ferma) ---
yawToCatch = atan2(Pcatch(2)-startXY(2), Pcatch(1)-startXY(1));
Wp = pathToBaseWaypoints(pathXY, yawToCatch, yawToCatch);
[QBpath, ~] = sampleWaypointPath(Wp, tt(2)-tt(1), vbase);
nb = size(QBpath,2);
QB = zeros(3, numel(tt));
for i=1:numel(tt)
    k = min(nb, 1+round(tt(i)/(tt(2)-tt(1))));
    QB(:,i) = QBpath(:,k);
end

% --- braccio nel tempo ---
if caught
    endPose = QBpath(:,end);
    ikopts.tol=1e-6; ikopts.maxIter=300;
    qCatch = inverseKinematicsWorld(robot, endPose, Pcatch, qHome, ikopts);
    tc = min(tt, tCatch);
    Qarm = quinticTrajectory(qHome, qCatch, tCatch, tc);   % [3xN]
else
    Qarm = repmat(qHome, 1, numel(tt));
end

% --- palla nel tempo ---
ball.L=objects.ball.L; ball.v0=objects.ball.v0; ball.g=g;
Pland = ballTrajectory(ball, tLand);
Ball = zeros(3, numel(tt));
for i=1:numel(tt)
    t=tt(i);
    if caught
        if t<=tCatch, Ball(:,i)=ballTrajectory(ball,t);
        else, T=forwardKinematicsWorld(robot,QB(:,i),Qarm(:,i)); Ball(:,i)=T(1:3,4); end
    else
        if t<=tLand, Ball(:,i)=ballTrajectory(ball,t);
        else, Ball(:,i)=[Pland(1);Pland(2);objects.ball.radius]; end
    end
end

% --- loop di disegno ---
for i=1:numel(tt)
    hRobot = drawRobot(robot, QB(:,i), Qarm(:,i), hRobot);
    set(hBall,'XData',Ball(1,i),'YData',Ball(2,i),'ZData',Ball(3,i));
    drawnow; pause(tt(2)*0.3);
end
end

% ======================================================================
function promptSpace(fig, hTitle, msg)
if ~ishandle(fig) || strcmp(get(fig,'Visible'),'off'), return; end
old = get(hTitle,'String');
set(hTitle,'String',msg,'Color',[0 0 0.7]); drawnow;
setappdata(fig,'goNext',false);
oldfcn = get(fig,'KeyPressFcn');
set(fig,'KeyPressFcn',@onKey);
while ishandle(fig) && ~getappdata(fig,'goNext'), pause(0.05); end
if ishandle(fig), set(fig,'KeyPressFcn',oldfcn); set(hTitle,'String',old,'Color','k'); end
end
function onKey(src,evt)
if strcmp(evt.Key,'space'), setappdata(src,'goNext',true); end
end

% ======================================================================
function h = drawPathLine(h, pathXY, color)
if ~isempty(h) && all(isvalid(h)), delete(h); end
h = plot3(pathXY(:,1), pathXY(:,2), 0.01*ones(size(pathXY,1),1), '.-', ...
    'Color', color, 'LineWidth', 2, 'MarkerSize', 9);
end

% ======================================================================
function ensurePath()
if exist('qLearnGrid','file')==2 && exist('planInterception','file')==2 && ...
   exist('sampleWaypointPath','file')==2
    return;
end
thisFile = mfilename('fullpath');
root = fileparts(fileparts(thisFile));
run(fullfile(root,'startup_project.m'));
end
