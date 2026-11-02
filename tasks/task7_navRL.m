function task7_navRL()
% Task 7: reinforcement learning che non impara un unico percorso come nel task3
% ma una politica globale (i punti di partenza possono variare)
%

ensurePath();
fprintf('\n===== TASK 7: NAVIGAZIONE DELLA BASE CON RL (politica globale) =====\n');

% ------------------------------------------------------------------
% AMBIENTE E GRIGLIA
% ------------------------------------------------------------------
robot   = createRobotModel();
objects = createNavScene();
grid = occupancyGrid(objects);
goalXY = objects.goal';
q_neutral = [0; pi/2; -5*pi/6];   % posa compatta (raggio ~0.12 m): alla meta non tocca i muri da nessun orientamento

% ------------------------------------------------------------------
% APPRENDIMENTO DELLA POLITICA GLOBALE (partenze casuali)
% ------------------------------------------------------------------
opts.episodes   = 8000;
opts.alpha      = 0.5;
opts.gamma      = 0.97;
opts.epsMax     = 1.0;
opts.epsMin     = 0.05;
opts.epsDecayEp = 6000;
opts.maxSteps   = 500;
opts.checkpoints= 8000;
opts.shape      = true;
opts.shapeC     = 0.10;
opts.logEvery   = 200;
opts.randomStart= true;        % <-- ogni episodio parte da una cella casuale
opts.armMargin  = 0.03;        % margine di sicurezza braccio-ostacolo
opts.armBlocked = armBlockedMask(robot, objects, grid, q_neutral, opts.armMargin);
opts.armPen     = -3;          % penalita' se il braccio tocca un muro

rng(1);
fprintf('Addestramento Q-learning (%d episodi, partenze casuali)...\n', opts.episodes);
[Q, ~, ~, hist] = qLearnGrid(grid, objects.demoStarts(:,1)', goalXY, opts);

% copertura: quante celle attraversa la politica per raggiungere la meta
[ok, tot] = policyCoverage(grid, Q, goalXY, opts.armBlocked);
fprintf('POTENZIALE: da %d/%d celle libere (%.1f%%) la politica raggiunge la meta.\n', ...
    ok, tot, 100*ok/tot);

% percorsi dimostrativi (politica greedy )
nStart = size(objects.demoStarts,2);
paths = cell(1,nStart);
for i=1:nStart
    paths{i} = greedyRollout(grid, Q, objects.demoStarts(:,i)', goalXY, opts.armBlocked);
end

% ------------------------------------------------------------------
% HEATMAP DELLA POLITICA
% ------------------------------------------------------------------
plotPolicyField(grid, Q, objects.goal, objects.demoStarts, ...
    'Task 7 - Politica di navigazione appresa (valore + frecce)');
cols = lines(nStart);
for i=1:nStart
    p = paths{i};
    plot(p(:,1), p(:,2), '-', 'Color', cols(i,:), 'LineWidth', 2);
end

% ------------------------------------------------------------------
% ANIMAZIONE 3D: stessa politica, partenze diverse
% ------------------------------------------------------------------
dt = 0.03; vbase = objects.plan.vbase;
fig = figure('Name','Task 7 - Navigazione della base (RL)','Color','w','Position',[100 80 900 760]);
setupFigureObstacles(objects);
hTitle = title('Task 7 - Politica di navigazione appresa con RL');

drawNavScene(objects);
hRobot = drawRobot(robot, [objects.demoStarts(:,1); 0], q_neutral);
hPath = [];

for i = 1:nStart
    startPose = [objects.demoStarts(:,i); 0];
    hRobot = drawRobot(robot, startPose, q_neutral, hRobot);
    pauseBetweenStarts(fig, hTitle, sprintf('Prossima partenza: %d di %d da [%.1f %.1f]', ...
        i, nStart, objects.demoStarts(1,i), objects.demoStarts(2,i)));
    set(hTitle,'String',sprintf('Partenza %d: la base naviga verso la piazzola', i));
    hPath = drawPathLine(hPath, paths{i}, cols(i,:));

    yaw0 = atan2(goalXY(2)-objects.demoStarts(2,i), goalXY(1)-objects.demoStarts(1,i));
    Wp = pathToBaseWaypoints(paths{i}, yaw0, yaw0);
    [QB,~] = sampleWaypointPath(Wp, dt, vbase);
    for k = 1:size(QB,2)
        hRobot = drawRobot(robot, QB(:,k), q_neutral, hRobot);
        drawnow; pause(dt*0.3);
    end
    set(hTitle,'String',sprintf('Partenza %d: arrivata alla piazzola!', i));
    pause(0.3);
end
set(hTitle,'String','Task 7 completato');
fprintf('Task completato.\n');

% ------------------------------------------------------------------
% CURVA DI APPRENDIMENTO
% ------------------------------------------------------------------
plotLearningCurve(hist, 'Task 7 - Curva di apprendimento (RL)');

end

% ======================================================================
function path = greedyRollout(grid, Q, startXY, goalXY, armBlocked)
[ny, nx] = size(grid.occ);
dR = [-1 -1 -1  0 0  1 1 1]; dC = [-1  0  1 -1 1 -1 0 1];
sIdx = @(r,c) (c-1)*ny + r;
[~,c] = min(abs(grid.xs - startXY(1))); [~,r] = min(abs(grid.ys - startXY(2)));
[r,c] = snapFree(grid, r, c);              % parti da una cella libera
[~,gc] = min(abs(grid.xs - goalXY(1))); [~,gr] = min(abs(grid.ys - goalXY(2)));
path = [grid.xs(c), grid.ys(r)];
vis = zeros(ny,nx); cap = 4*(nx+ny);
for k=1:cap
    if r==gr && c==gc, break; end
    [~,a] = max(Q(sIdx(r,c),:));
    nr=r+dR(a); nc=c+dC(a);
    if nr<1||nr>ny||nc<1||nc>nx||grid.occ(nr,nc), break; end
    if ~isempty(armBlocked) && ~(nr==gr&&nc==gc) && armBlocked(nr,nc,a), break; end
    r=nr; c=nc; path(end+1,:)=[grid.xs(c), grid.ys(r)]; %#ok<AGROW>
    vis(r,c)=vis(r,c)+1; if vis(r,c)>=3, break; end
end
end

% ======================================================================
function [r,c] = snapFree(grid, r, c)
[ny, nx] = size(grid.occ);
if ~grid.occ(r,c), return; end
for rad=1:max(ny,nx)
    for dr=-rad:rad
        for dc=-rad:rad
            rr=r+dr; cc=c+dc;
            if rr<1||rr>ny||cc<1||cc>nx, continue; end
            if ~grid.occ(rr,cc), r=rr; c=cc; return; end
        end
    end
end
end

% ======================================================================
function [ok, tot] = policyCoverage(grid, Q, goalXY, armBlocked)
[ny, nx] = size(grid.occ);
dR = [-1 -1 -1  0 0  1 1 1]; dC = [-1  0  1 -1 1 -1 0 1];
sIdx = @(r,c) (c-1)*ny + r;
[~,gc] = min(abs(grid.xs - goalXY(1))); [~,gr] = min(abs(grid.ys - goalXY(2)));
ok=0; tot=0; cap=4*(nx+ny);
for r0=1:ny
    for c0=1:nx
        if grid.occ(r0,c0), continue; end
        tot=tot+1; r=r0; c=c0; vis=zeros(ny,nx); reached=false;
        for k=1:cap
            if r==gr && c==gc, reached=true; break; end
            [~,a]=max(Q(sIdx(r,c),:)); nr=r+dR(a); nc=c+dC(a);
            if nr<1||nr>ny||nc<1||nc>nx||grid.occ(nr,nc), break; end
            if ~isempty(armBlocked) && ~(nr==gr&&nc==gc) && armBlocked(nr,nc,a), break; end
            r=nr; c=nc; vis(r,c)=vis(r,c)+1; if vis(r,c)>=3, break; end
        end
        if reached, ok=ok+1; end
    end
end
end

% ======================================================================
function h = drawPathLine(h, pathXY, color)
if ~isempty(h) && all(isvalid(h)), delete(h); end
h = plot3(pathXY(:,1), pathXY(:,2), 0.01*ones(size(pathXY,1),1), '.-', ...
    'Color', color, 'LineWidth', 2, 'MarkerSize', 8);
end

% ======================================================================
function pauseBetweenStarts(fig, hTitle, msg)

if ~ishandle(fig) || strcmp(get(fig,'Visible'),'off'), return; end
old = get(hTitle,'String');
set(hTitle,'String',msg,'Color',[0 0 0.7]); drawnow;
pause(2);
if ishandle(fig), set(hTitle,'String',old,'Color','k'); end
end

% ======================================================================
function ensurePath()
if exist('qLearnGrid','file')==2 && exist('createNavScene','file')==2 && ...
   exist('plotPolicyField','file')==2
    return;
end
thisFile = mfilename('fullpath');
root = fileparts(fileparts(thisFile));
run(fullfile(root,'startup_project.m'));
end
