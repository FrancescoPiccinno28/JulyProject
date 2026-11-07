function task8_learnParameters(varargin)
% TASK 8: identificazione dei PARAMETRI FISICI del braccio con Reinforcement
% Learning.
%
% Il robot NON conosce i valori veri di alcuni parametri del braccio
% (lunghezze L1,L2 e masse m2,m3). Per raggiungere dei punti bersaglio usa un
% REACH CONTROLLATO A COPPIA (computed torque, come nel task 1b) basato sul
% suo MODELLO IPOTIZZATO. Siccome il modello e' sbagliato:
%   - lunghezze errate -> la pianificazione (IK) sbaglia  -> errore di posizione (cinematico)
%   - masse errate     -> il controllore insegue male      -> errore di posizione (dinamico)
% Osservando SOLO l'errore di posizione dell'EE su alcuni bersagli, un
% Q-learning su una GRIGLIA DI PARAMETRI impara quali valori rendono minimo
% l'errore: cioe' i parametri VERI.
%
% La base si sposta in modo cinematico (direzione nota) nella posa da cui il
% braccio raggiunge i bersagli; l'identificazione riguarda il braccio.
%
% Uso:  task8_learnParameters              % istanza piena (con animazione + grafici)
%       task8_learnParameters('fast')      % istanza ridotta
%       task8_learnParameters('fast','noplot')

ensurePath();
fprintf('\n===== TASK 8: APPRENDIMENTO DEI PARAMETRI FISICI (RL) =====\n');

fast   = any(strcmpi(varargin,'fast'));
doPlot = ~any(strcmpi(varargin,'noplot'));

% ---------------- MODELLI ----------------
robot    = createRobotModel();
armTrue  = robot.arm;                 % parametri VERI (ignoti al robot)
basePose = [0.5; 0.0; 0.0];           % posa della base (cinematica, nota)

truth = [armTrue.L1, armTrue.L2, armTrue.m(2), armTrue.m(3)];
pName = {'L1','L2','m2','m3'};
pUnit = {'m','m','kg','kg'};

% ---------------- GRIGLIA DEI PARAMETRI ----------------
if fast, kk = (-1:1); else, kk = (-2:2); end
G1 = armTrue.L1   + kk*0.03;     % candidati L1 [m]
G2 = armTrue.L2   + kk*0.03;     % candidati L2 [m]
G3 = armTrue.m(2) + kk*0.20;     % candidati m2 [kg]
G4 = armTrue.m(3) + kk*0.20;     % candidati m3 [kg]
grids = {G1,G2,G3,G4};
dims  = cellfun(@numel, grids);
trueIdx = zeros(1,4);
for d=1:4, [~,trueIdx(d)] = min(abs(grids{d}-truth(d))); end

% ---------------- BERSAGLI DI PROVA (raggiungibili dal braccio VERO) ----------------
if fast, nProbe = 1; else, nProbe = 3; end
qProbe = [ 0.4  -0.3   0.2;
           0.6   0.9   0.4;
          -1.0  -0.7  -1.3];
qProbe = qProbe(:,1:nProbe);
Ptar = zeros(3,nProbe);
robotT = setArm(robot, armTrue);
for k=1:nProbe
    T = forwardKinematicsWorld(robotT, basePose, qProbe(:,k));
    Ptar(:,k) = T(1:3,4);            % bersaglio = dove arriva il braccio VERO
end

% ---------------- CONTROLLO (computed torque, come task1b) ----------------
wn = 20; gains.Kp = wn^2; gains.Kd = 2*wn;
if fast, dt = 0.05; T_reach = 0.5; else, dt = 0.03; T_reach = 0.8; end
qHome = robot.q0.arm;

% ---------------- PRECALCOLO DELLA MAPPA DI ERRORE E(theta) ----------------
fprintf('Precalcolo mappa di errore su %d celle (%d bersagli)...\n', prod(dims), nProbe);
E = inf(dims);
N = prod(dims);
for lin = 1:N
    [i1,i2,i3,i4] = ind2sub(dims, lin);
    armG   = armWithParams(armTrue, G1(i1), G2(i2), G3(i3), G4(i4));
    robotG = setArm(robot, armG);
    e = 0;
    for k = 1:nProbe
        e = e + reachError(robotT, robotG, armTrue, armG, basePose, Ptar(:,k), qHome, dt, T_reach, gains);
    end
    E(lin) = e/nProbe;               % errore medio di posizione [m]
    if mod(lin, max(1,round(N/10)))==0, fprintf('  %3.0f%%\n', 100*lin/N); end
end
minE = min(E(:));
fprintf('Errore minimo sulla griglia: %.4f m (0 = parametri veri)\n', minE);

% ---------------- Q-LEARNING SULLA GRIGLIA DI PARAMETRI ----------------
if fast, opts.episodes = 800; else, opts.episodes = 4000; end
opts.alpha=0.5; opts.gamma=0.95;
opts.epsMax=1; opts.epsMin=0.05; opts.epsDecayEp=round(0.75*opts.episodes);
opts.maxSteps=200; opts.tol = max(1e-3, minE+5e-4);
opts.shapeC = 0.5; opts.checkpoints = unique(round(linspace(1,opts.episodes,6)));
rng(1);
fprintf('Addestramento Q-learning su 4 parametri (%d episodi)...\n', opts.episodes);
[~, snaps, hist] = qLearnParams(E, grids, trueIdx, opts);

% ---------------- RISULTATO ----------------
est = snaps(end).theta;
fprintf('\n--- Parametri identificati ---\n');
fprintf('%-4s  %8s  %8s  %8s\n','par','vero','stima','errore');
for d=1:4
    fprintf('%-4s  %8.3f  %8.3f  %+8.3f  %s\n', pName{d}, truth(d), est(d), est(d)-truth(d), pUnit{d});
end
tolP = [0.031 0.031 0.21 0.21];
if all(abs(est-truth) < tolP)
    fprintf('=> parametri veri IDENTIFICATI (entro un passo di griglia).\n');
else
    fprintf('=> stima vicina ai valori veri (vedi tabella).\n');
end

% ---------------- ANIMAZIONE + GRAFICI ----------------
if doPlot
    animateAttempts(robotT, armTrue, basePose, Ptar(:,1), snaps, dt, T_reach, gains);
    plotParamLearning(hist, snaps, grids, truth, pName);
end
end

% ======================================================================
function r = setArm(robot, arm)
r = robot; r.arm = arm;
end

% ======================================================================
function arm2 = armWithParams(arm, L1, L2, m2, m3)
% Copia del braccio con lunghezze/masse alterate, rigenerando DH, baricentri
% e inerzie in modo COERENTE con createArmModel.
arm2 = arm;
arm2.L1 = L1; arm2.L2 = L2;
arm2.DH(2,1) = L1; arm2.DH(3,1) = L2;
arm2.m(2) = m2; arm2.m(3) = m3;
arm2.link_length = [arm.L0, L1, L2];
arm2.com = { [0; -arm.L0/2; 0], [-L1/2; 0; 0], [-L2/2; 0; 0] };
for i = 1:3
    l = arm2.link_length(i); m_i = arm2.m(i);
    It = (1/12)*m_i*l^2;  Il = 0.5*m_i*arm2.r(i)^2;
    if i == 1, arm2.I{i} = diag([It, Il, It]);
    else,      arm2.I{i} = diag([Il, It, It]); end
end
end

% ======================================================================
function err = reachError(robotT, robotG, armTrue, armG, basePose, Ptarget, qHome, dt, T, gains)
% Un esperimento: pianifica con il modello IPOTIZZATO, esegue con reach a
% coppia sull'impianto VERO, misura l'errore di posizione dell'EE.
ikopts.tol = 1e-6; ikopts.maxIter = 200;
qref = inverseKinematicsWorld(robotG, basePose, Ptarget, qHome, ikopts);  % IK con lunghezze presunte
t = 0:dt:T;
[Qr,QDr,QDDr] = quinticTrajectory(qHome, qref, T, t);
Qsim = simulateArmControl(armTrue, armG, 'ct', Qr, QDr, QDDr, dt, gains);  % impianto vero, controllore presunto
qEnd = Qsim(:,end);
Tend = forwardKinematicsWorld(robotT, basePose, qEnd);                     % dove arriva DAVVERO l'EE
err  = norm(Tend(1:3,4) - Ptarget);
end

% ======================================================================
function [Q, snaps, hist] = qLearnParams(E, grids, trueIdx, opts) %#ok<INUSD>
% Q-learning su una griglia di PARAMETRI. Stato = indici dei parametri
% candidati; azioni = +/- un passo su un parametro; meta = celle a errore
% minimo (i parametri veri). Struttura analoga a qLearnJoints (task4c).
dims = size(E); nD = numel(dims); nA = 2*nD;
dA = zeros(nA,nD);
for d=1:nD, dA(2*d-1,d) = 1; dA(2*d,d) = -1; end
idx = @(s) s(1) + (s(2)-1)*dims(1) + (s(3)-1)*dims(1)*dims(2) ...
             + (s(4)-1)*dims(1)*dims(2)*dims(3);
goal = E <= opts.tol;
Q = zeros(prod(dims), nA);
Phi = @(s) -opts.shapeC * E(idx(s));

% start: angolo opposto ai valori veri (guess deliberatamente sbagliato)
s0 = zeros(1,nD);
for d=1:nD
    if trueIdx(d) <= dims(d)/2, s0(d) = dims(d); else, s0(d) = 1; end
end

snaps = struct('episode',{},'theta',{},'err',{},'success',{});
hist.reward=zeros(1,opts.episodes); hist.steps=zeros(1,opts.episodes);
hist.success=zeros(1,opts.episodes); hist.eps=zeros(1,opts.episodes);
ck=false(1,opts.episodes+1); ck(opts.checkpoints(opts.checkpoints<=opts.episodes))=true;

for ep = 1:opts.episodes
    eps = max(opts.epsMin, opts.epsMax*(1 - ep/opts.epsDecayEp));
    s = s0; si = idx(s); R = 0; reached = false; nst = 0;
    for step = 1:opts.maxSteps
        nst = step;
        if rand < eps, a = randi(nA); else, [~,a] = max(Q(si,:)); end
        ns = s + dA(a,:);
        blocked = any(ns<1) || any(ns>dims);
        if blocked
            rB = -3; nsv = s; nsi = si;
        else
            nsv = ns; nsi = idx(ns);
            if goal(nsi), rB = 100; else, rB = -1; end
        end
        rew = rB;
        if ~blocked, rew = rew + opts.gamma*Phi(nsv) - Phi(s); end
        if ~blocked && goal(nsi)
            Q(si,a) = Q(si,a) + opts.alpha*(rew - Q(si,a));
        else
            Q(si,a) = Q(si,a) + opts.alpha*(rew + opts.gamma*max(Q(nsi,:)) - Q(si,a));
        end
        R = R + rB; s = nsv; si = nsi;
        if goal(si), reached = true; break; end
    end
    hist.reward(ep)=R; hist.steps(ep)=nst; hist.success(ep)=reached; hist.eps(ep)=eps;
    if ck(ep)
        [th,er,su] = rollParams(Q, E, grids, dims, dA, idx, s0, goal);
        snaps(end+1) = struct('episode',ep,'theta',th,'err',er,'success',su); %#ok<AGROW>
    end
end
[th,er,su] = rollParams(Q, E, grids, dims, dA, idx, s0, goal);
snaps(end+1) = struct('episode',opts.episodes,'theta',th,'err',er,'success',su);
end

% ======================================================================
function [theta, err, su] = rollParams(Q, E, grids, dims, dA, idx, s0, goal)
% Rollout greedy: dalla guess iniziale segue la politica pura verso la cella
% a errore minimo. Restituisce i parametri stimati e il loro errore.
s = s0; cap = 4*sum(dims); su = false;
vis = zeros(prod(dims),1);
for k = 1:cap
    if goal(idx(s)), su = true; break; end
    [~,a] = max(Q(idx(s),:));
    ns = s + dA(a,:);
    if any(ns<1) || any(ns>dims), break; end
    s = ns;
    key = idx(s); vis(key) = vis(key)+1;
    if vis(key) >= 3, break; end
end
theta = [grids{1}(s(1)), grids{2}(s(2)), grids{3}(s(3)), grids{4}(s(4))];
err   = E(idx(s));
end

% ======================================================================
function animateAttempts(robotTrue, armTrue, basePose, Ptarget, snaps, dt, T, gains)
% Anima il reach del robot VERO comandato con i parametri di alcune iterazioni
% dell'apprendimento: 2 iterazioni con parametri ancora SBAGLIATI (che MANCANO
% il bersaglio) e quella finale coi parametri APPRESI (che lo CENTRA).
finalI = numel(snaps);
cand = setdiff(1:numel(snaps), finalI);
[~,ord] = sort([snaps(cand).err], 'descend');     % le piu' sbagliate prima
cand = cand(ord);
nMiss = min(2, numel(cand));
sel = sort(cand(1:nMiss));                         % 2 peggiori, in ordine di apprendimento
sel = [sel, finalI];

figure('Name','Task 8 - Reach del robot (parametri sbagliati vs appresi)', ...
    'Color','w','Position',[100 80 920 740]);
hold on; grid on; axis equal; view(135,20);
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
xlim([basePose(1)-0.75, basePose(1)+0.75]); ylim([-0.75 0.75]); zlim([0 0.95]);
plot3(Ptarget(1),Ptarget(2),Ptarget(3),'p','MarkerSize',20, ...
    'MarkerFaceColor',[0.95 0.75 0.1],'MarkerEdgeColor','k');   % bersaglio
hTitle = title('Task 8 - Reach');
camlight('headlight'); lighting gouraud;

qHome  = robotTrue.q0.arm;
hRobot = drawRobot(robotTrue, basePose, qHome);
hMiss  = [];
ikopts.tol = 1e-6; ikopts.maxIter = 200;

for j = 1:numel(sel)
    s  = snaps(sel(j));
    th = s.theta;
    isFinal = (sel(j) == finalI);
    armG   = armWithParams(armTrue, th(1), th(2), th(3), th(4));
    robotG = robotTrue; robotG.arm = armG;
    qref   = inverseKinematicsWorld(robotG, basePose, Ptarget, qHome, ikopts);
    t = 0:dt:T; [Qr,QDr,QDDr] = quinticTrajectory(qHome, qref, T, t);
    Qsim = simulateArmControl(armTrue, armG, 'ct', Qr, QDr, QDDr, dt, gains);

    hRobot = drawRobot(robotTrue, basePose, qHome, hRobot);     % riparti da home
    if isFinal
        set(hTitle,'String',sprintf('Iterazione finale (ep %d): parametri APPRESI', s.episode), 'Color',[0 0 0.6]);
    else
        set(hTitle,'String',sprintf('ep %d: parametri SBAGLIATI  [L1=%.2f L2=%.2f m2=%.2f m3=%.2f]', ...
            s.episode, th(1),th(2),th(3),th(4)), 'Color',[0 0 0.6]);
    end
    drawnow; pause(0.9);

    for i = 1:size(Qsim,2)
        hRobot = drawRobot(robotTrue, basePose, Qsim(:,i), hRobot);
        drawnow; pause(dt*0.6);
    end

    Tend = forwardKinematicsWorld(robotTrue, basePose, Qsim(:,end));
    pend = Tend(1:3,4); err = norm(pend - Ptarget);
    if ~isempty(hMiss) && all(isvalid(hMiss)), delete(hMiss); end
    if err < 0.01
        set(hTitle,'String',sprintf('CENTRATO!  (errore %.1f cm) - parametri corretti', err*100), 'Color',[0 0.5 0]);
        hMiss = [];
    else
        hMiss = plot3([pend(1) Ptarget(1)],[pend(2) Ptarget(2)],[pend(3) Ptarget(3)], ...
            'r--o','LineWidth',1.6,'MarkerSize',6);
        set(hTitle,'String',sprintf('MANCATO di %.1f cm - parametri sbagliati', err*100), 'Color',[0.75 0 0]);
    end
    drawnow; pause(1.5);
end
end

% ======================================================================
function plotParamLearning(hist, snaps, grids, truth, pName) %#ok<INUSD>
epsv = [snaps.episode];
TH = cat(1, snaps.theta);
figure('Name','Task 8 - Apprendimento parametri (RL)','Color','w','Position',[120 120 900 640]);
subplot(2,1,1); hold on; grid on;
cols = lines(4);
h = gobjects(1,4);
for d = 1:4
    h(d) = plot(epsv, TH(:,d), '-o','Color',cols(d,:),'LineWidth',1.6,'MarkerSize',4);
    yline(truth(d),'--','Color',cols(d,:));
end
xlabel('episodio (checkpoint)'); ylabel('valore stimato');
title('Convergenza dei parametri stimati verso i valori veri (tratteggiati)');
legend(h, pName, 'Location','best');
subplot(2,1,2);
plot(hist.reward,'LineWidth',1.2); grid on;
xlabel('episodio'); ylabel('ricompensa'); title('Curva di apprendimento (ricompensa per episodio)');
end

% ======================================================================
function ensurePath()
if exist('createRobotModel','file')==2 && exist('simulateArmControl','file')==2 && ...
   exist('quinticTrajectory','file')==2
    return;
end
thisFile = mfilename('fullpath');
root = fileparts(fileparts(thisFile));
run(fullfile(root,'startup_project.m'));
end
