function task9_pegInHole()
% TASK 9: PEG-IN-HOLE FRONTALE con AVVITAMENTO.
%
% Il robot sta DI FRONTE a un piano verticale e vi avvita una vite ENTRANDO
% IN AVANTI: il braccio si distende verso il piano e l'utensile (avvitatore)
% ruota attorno all'asse dell'AVAMBRACCIO, che e' anche l'asse del foro.
%
% Modello: createArmModelPeg (5-DOF) = 3 giunti di posizionamento + un frame
% di riorientamento (fisso) + il giunto di SPIN attorno all'avambraccio.
% Posizionamento: IK sui 3 giunti con l'utensile come estensione
% dell'avambraccio (la punta = EE + Ltool*avambraccio).
% Avvitamento e avanzamento sono ACCOPPIATI dal passo (avanzamento = passo *
% giri). Il moto e' generato dalla DINAMICA (controllo a coppia, task1b).

ensurePath();
fprintf('\n===== TASK 9: PEG-IN-HOLE FRONTALE (avvitamento) =====\n');

% --- robot: 5-DOF per dinamica/animazione, 3-DOF per il posizionamento ---
robot       = createRobotModel();  robot.arm  = createArmModelPeg();
robot3      = createRobotModel();                 % stessi primi 3 giunti
arm         = robot.arm;
Ltool       = arm.Ltool;
basePose    = [0; 0; 0];
qHome       = [0; pi/4; -pi/2; 0; 0];

% --- geometria vite / foro ---
pitch = 0.01; Nturn = 3; depth = pitch*Nturn;
rhole = 0.02; rpeg = 0.012;
fprintf('Vite: passo=%.0f mm/giro, %d giri -> profondita'' = %.0f mm\n', pitch*1000, Nturn, depth*1000);

% --- approccio FRONTALE: avambraccio orizzontale verso +x (verso il piano) ---
qApp3 = [0; 0.9; -0.91];
[~, Tall3] = forwardKinematicsWorld(robot3, basePose, qApp3);
EEapp    = Tall3{end}(1:3,4);
holeAxis = Tall3{end}(1:3,1); holeAxis = holeAxis/norm(holeAxis);  % avambraccio = asse vite
Pentry   = EEapp + Ltool*holeAxis;                % punta all'approccio = imbocco foro
qApp     = [qApp3; 0; 0];
fprintf('Imbocco foro = [%.3f %.3f %.3f] (piano verticale davanti al robot)\n', Pentry);
fprintf('Asse vite (avambraccio) = [%.3f %.3f %.3f] -> ingresso in avanti\n', holeAxis);

dt = 0.03; ikopts.tol = 1e-6; ikopts.maxIter = 300;

% --- FASE 1: avvicinamento (quintica qHome -> qApp) ---
Tapp = 1.8; t1 = 0:dt:Tapp;
[Qa,QDa,QDDa] = quinticTrajectory(qHome, qApp, Tapp, t1);

% --- FASE 2: avvitamento (la punta avanza lungo l'avambraccio, q5 avvita) ---
Tins = 3.0; t2 = 0:dt:Tins; ns = numel(t2);
sProf = quinticTrajectory(0, depth, Tins, t2);
Qi = zeros(5, ns); qg = qApp3;
for i = 1:ns
    Ptip = Pentry + sProf(i)*holeAxis;                        % punta target (dentro il foro)
    qg = ikTip(robot3, basePose, Ptip, qg, Ltool, ikopts);   % IK 3 giunti (utensile = estensione avambraccio)
    q5 = (2*pi/pitch)*sProf(i);                              % AVVITAMENTO: angolo = (2pi/passo)*avanzamento
    Qi(:,i) = [qg; 0; q5];
end
QDi = gradcols(Qi, dt); QDDi = gradcols(QDi, dt);

Qref = [Qa, Qi]; QDref = [QDa, QDi]; QDDref = [QDDa, QDDi];
Nall = size(Qref,2);

% --- DINAMICA: controllo a coppia (come task1b) ---
gains.Kp = 400; gains.Kd = 40;
[Qsim,~,TAU] = simulateArmControl(arm, arm, 'ct', Qref, QDref, QDDref, dt, gains);
fprintf('Controllo a coppia (Kp=400, Kd=40): errore inseguimento max = %.2e rad\n', max(abs(Qref(:)-Qsim(:))));

% --- verifica inserimento ---
[~, TallEnd] = forwardKinematicsWorld(robot, basePose, Qsim(:,end));
tipEnd = TallEnd{end}(1:3,4); inserted = dot(tipEnd - Pentry, holeAxis);
fprintf('Profondita'' raggiunta = %.1f mm (obiettivo %.1f mm), giri = %.2f\n', ...
    inserted*1000, depth*1000, Qsim(5,end)/(2*pi));

% --- ANIMAZIONE ---
figure('Name','Task 9 - Peg-in-hole frontale (avvitamento)','Color','w','Position',[100 80 940 740]);
hold on; grid on; axis equal; view(55,18);
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
xlim([-0.25 0.75]); ylim([-0.45 0.45]); zlim([0 0.65]);
camlight('headlight'); lighting gouraud;
drawPegScene(Pentry, holeAxis, rhole);            % piano verticale frontale + foro
hRobot = drawRobot(robot, basePose, Qsim(:,1));
hPeg   = drawPeg([], holeAxis, 0, rpeg, []);
hTitle = title('Task 9 - avvicinamento');

for i = 1:Nall
    hRobot = drawRobot(robot, basePose, Qsim(:,i), hRobot);
    [~, Ti] = forwardKinematicsWorld(robot, basePose, Qsim(:,i));
    tip = Ti{end}(1:3,4);
    hPeg = drawPeg(tip, holeAxis, Qsim(5,i), rpeg, hPeg);
    if i <= numel(t1)
        set(hTitle,'String','Fase 1: il robot si porta di fronte al piano');
    else
        set(hTitle,'String',sprintf('Fase 2: avvitamento frontale (%.1f giri)', Qsim(5,i)/(2*pi)));
    end
    drawnow; pause(dt*0.5);
end
set(hTitle,'String',sprintf('Vite inserita: %.0f mm in %.1f giri', inserted*1000, Qsim(5,end)/(2*pi)));
fprintf('Task completato.\n');

plotPeg(Qref, Qsim, TAU, dt, numel(t1));
end

% ======================================================================
function q3 = ikTip(robot3, basePose, Ptip, q0, Ltool, ikopts)
% IK sui 3 giunti per portare la PUNTA (= EE + Ltool*avambraccio) su Ptip.
% L'utensile e' un'estensione dell'avambraccio, quindi si itera: si posiziona
% l'EE in Ptip - Ltool*avambraccio, aggiornando la direzione dell'avambraccio.
q3 = q0;
for it = 1:6
    [~, Tall] = forwardKinematicsWorld(robot3, basePose, q3);
    fore = Tall{end}(1:3,1); fore = fore/norm(fore);
    q3 = inverseKinematicsWorld(robot3, basePose, Ptip - Ltool*fore, q3, ikopts);
end
end

% ======================================================================
function D = gradcols(X, dt)
D = zeros(size(X));
for r = 1:size(X,1), D(r,:) = gradient(X(r,:), dt); end
end

% ======================================================================
function drawPegScene(P, ax, rhole)
% Piano verticale (perpendicolare all'asse del foro) e foro.
ax = ax/norm(ax);
u = cross(ax, [0;0;1]); if norm(u)<1e-6, u = [1;0;0]; end, u = u/norm(u);
v = cross(ax, u);
w = 0.16;
C = [P+w*u+w*v, P-w*u+w*v, P-w*u-w*v, P+w*u-w*v];
patch('XData',C(1,:),'YData',C(2,:),'ZData',C(3,:), ...
      'FaceColor',[0.62 0.52 0.42],'FaceAlpha',0.5,'EdgeColor',[0.3 0.25 0.2]);
th = linspace(0,2*pi,41);
ring = P + rhole*(cos(th).*u + sin(th).*v);
plot3(ring(1,:),ring(2,:),ring(3,:),'-','Color',[0.1 0.1 0.1],'LineWidth',2.5);
end

% ======================================================================
function h = drawPeg(tip, ax, q5, rpeg, h)
% Vite (corpo lungo l'asse) con tacca radiale che gira con q5 (avvitamento).
if isempty(tip), h = []; return; end
ax = ax/norm(ax);
u = cross(ax, [0;0;1]); if norm(u)<1e-6, u = [1;0;0]; end, u = u/norm(u);
v = cross(ax, u);
Lp = 0.05;
a0 = tip - Lp*ax;
X = [a0(1) tip(1)]; Y = [a0(2) tip(2)]; Z = [a0(3) tip(3)];
rad = rpeg*(cos(q5)*u + sin(q5)*v);
m0 = a0 + rad; m1 = a0 - rad;
if isempty(h)
    h.body = plot3(X,Y,Z,'-','Color',[0.75 0.1 0.1],'LineWidth',7);
    h.tick = plot3([m0(1) m1(1)],[m0(2) m1(2)],[m0(3) m1(3)],'-','Color',[0.95 0.9 0.2],'LineWidth',2.5);
else
    set(h.body,'XData',X,'YData',Y,'ZData',Z);
    set(h.tick,'XData',[m0(1) m1(1)],'YData',[m0(2) m1(2)],'ZData',[m0(3) m1(3)]);
end
end

% ======================================================================
function plotPeg(Qref, Qsim, TAU, dt, n1)
N = size(Qref,2); t = (0:N-1)*dt;
figure('Name','Task 9 - Andamenti','Color','w','Position',[1050 90 700 740]);
subplot(3,1,1);
plot(t, Qref(1:3,:)','--','LineWidth',1.1); hold on; set(gca,'ColorOrderIndex',1);
plot(t, Qsim(1:3,:)','-','LineWidth',1.4); grid on;
ylabel('q_{1..3} [rad]'); title('Giunti di posizionamento: riferimento (--) vs simulato (-)');
xline(n1*dt,'k:','avvitamento');
subplot(3,1,2);
plot(t, Qsim(5,:)/(2*pi),'LineWidth',1.6); grid on;
ylabel('giri'); title('Avvitamento: rotazione del giunto di spin (giri)');
xline(n1*dt,'k:');
subplot(3,1,3);
plot(t, TAU','LineWidth',1.3); grid on;
xlabel('t [s]'); ylabel('\tau [Nm]'); title('Coppie di giunto (controllo a coppia)');
legend('\tau_1','\tau_2','\tau_3','\tau_4 (polso)','\tau_5 (spin)','Location','best');
end

% ======================================================================
function ensurePath()
if exist('createArmModelPeg','file')==2 && exist('simulateArmControl','file')==2 && ...
   exist('quinticTrajectory','file')==2
    return;
end
thisFile = mfilename('fullpath');
root = fileparts(fileparts(thisFile));
run(fullfile(root,'startup_project.m'));
end
