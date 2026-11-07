function task9_pegInHole()
% TASK 9: PEG-IN-HOLE con AVVITAMENTO.
%
% Il robot usa un braccio 4-DOF (createArmModelPeg): 3 giunti di
% posizionamento + un 4o giunto di SPIN dell'utensile (avvitatore). Porta la
% punta della vite all'imbocco del foro e la AVVITA dentro: la rotazione del
% 4o giunto e l'avanzamento assiale sono ACCOPPIATI dal passo della vite
% (avanzamento = passo * numero di giri). Il moto e' generato dalla DINAMICA
% (controllo a coppia, come nel task1b).
%
% Il foro e' su un piano VERTICALE, allineato all'asse naturale dell'utensile
% (z3, orizzontale): la vite entra orizzontalmente.

ensurePath();
fprintf('\n===== TASK 9: PEG-IN-HOLE (avvitamento) =====\n');

% --- robot con braccio 4-DOF (base invariata) ---
robot     = createRobotModel();
robot.arm = createArmModelPeg();
arm       = robot.arm;
basePose  = [0; 0; 0];
qHome     = [0; pi/4; -pi/2; 0];

% --- geometria vite / foro ---
pitch = 0.01;          % passo della vite [m/giro]
Nturn = 3;             % giri di avvitamento
depth = pitch*Nturn;   % profondita' di inserimento [m]
rhole = 0.02;          % raggio del foro [m]
rpeg  = 0.012;         % raggio della vite [m]
fprintf('Vite: passo=%.0f mm/giro, %d giri -> profondita'' = %.0f mm\n', pitch*1000, Nturn, depth*1000);

% --- configurazione di approccio e geometria del foro ---
% L'asse del foro = asse dell'utensile (z3) nella posa di approccio: cosi' la
% vite e il foro sono allineati per costruzione.
qApp = [0.2; 0.4; -0.9; 0];
[~, Tall] = forwardKinematicsWorld(robot, basePose, qApp);
Pentry   = Tall{end}(1:3,4);               % imbocco del foro = punta all'approccio
holeAxis = Tall{4}(1:3,3); holeAxis = holeAxis/norm(holeAxis);   % asse utensile z3
fprintf('Imbocco foro = [%.3f %.3f %.3f], asse = [%.2f %.2f %.2f]\n', Pentry, holeAxis);

dt = 0.03;
ikopts.tol = 1e-6; ikopts.maxIter = 300;

% --- FASE 1: avvicinamento (quintica qHome -> qApp) ---
Tapp = 1.5; t1 = 0:dt:Tapp;
[Qa,QDa,QDDa] = quinticTrajectory(qHome, qApp, Tapp, t1);

% --- FASE 2: avvitamento (la punta avanza lungo holeAxis, q4 avvita) ---
Tins = 3.0; t2 = 0:dt:Tins; ns = numel(t2);
sProf = quinticTrajectory(0, depth, Tins, t2);       % avanzamento assiale 0 -> depth
Qi = zeros(4, ns); qg = qApp;
for i = 1:ns
    Pi = Pentry + sProf(i)*holeAxis;                 % punta target (dentro il foro)
    qp = inverseKinematicsWorld(robot, basePose, Pi, qg, ikopts);
    q4 = (2*pi/pitch)*sProf(i);                      % AVVITAMENTO: angolo = (2pi/passo)*avanzamento
    Qi(:,i) = [qp(1:3); q4];
    qg = Qi(:,i);
end
QDi  = gradcols(Qi, dt);
QDDi = gradcols(QDi, dt);

% --- riferimento completo (posizione/velocita'/accelerazione) ---
Qref = [Qa, Qi]; QDref = [QDa, QDi]; QDDref = [QDDa, QDDi];
Nall = size(Qref,2);

% --- DINAMICA: controllo a coppia (come task1b) ---
gains.Kp = 400; gains.Kd = 40;
[Qsim,~,TAU] = simulateArmControl(arm, arm, 'ct', Qref, QDref, QDDref, dt, gains);
fprintf('Controllo a coppia (Kp=400, Kd=40): errore inseguimento max = %.2e rad\n', max(abs(Qref(:)-Qsim(:))));

% --- verifica inserimento ---
[~, TallEnd] = forwardKinematicsWorld(robot, basePose, Qsim(:,end));
tipEnd   = TallEnd{end}(1:3,4);
inserted = dot(tipEnd - Pentry, holeAxis);
fprintf('Profondita'' raggiunta = %.1f mm (obiettivo %.1f mm), giri = %.2f\n', ...
    inserted*1000, depth*1000, Qsim(4,end)/(2*pi));

% --- ANIMAZIONE ---
figure('Name','Task 9 - Peg-in-hole (avvitamento)','Color','w','Position',[100 80 920 740]);
hold on; grid on; axis equal; view(135,18);
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
xlim([-0.2 0.9]); ylim([-0.6 0.4]); zlim([0 0.6]);
camlight('headlight'); lighting gouraud;
drawPegScene(Pentry, holeAxis, rhole);            % foro + parete (fissi)
hRobot = drawRobot(robot, basePose, Qsim(:,1));
hPeg   = drawPeg([], holeAxis, 0, rpeg, []);
hTitle = title('Task 9 - avvicinamento');

for i = 1:Nall
    hRobot = drawRobot(robot, basePose, Qsim(:,i), hRobot);
    [~, Ti] = forwardKinematicsWorld(robot, basePose, Qsim(:,i));
    tip = Ti{end}(1:3,4);
    hPeg = drawPeg(tip, holeAxis, Qsim(4,i), rpeg, hPeg);
    if i <= numel(t1)
        set(hTitle,'String','Fase 1: avvicinamento al foro');
    else
        set(hTitle,'String',sprintf('Fase 2: avvitamento della vite (%.1f giri)', Qsim(4,i)/(2*pi)));
    end
    drawnow; pause(dt*0.5);
end
set(hTitle,'String',sprintf('Vite inserita: %.0f mm in %.1f giri', inserted*1000, Qsim(4,end)/(2*pi)));
fprintf('Task completato.\n');

% --- GRAFICI ---
plotPeg(Qref, Qsim, TAU, dt, numel(t1));
end

% ======================================================================
function D = gradcols(X, dt)
D = zeros(size(X));
for r = 1:size(X,1), D(r,:) = gradient(X(r,:), dt); end
end

% ======================================================================
function drawPegScene(P, ax, rhole)
% Disegna la parete (quadrato perpendicolare all'asse del foro) e il foro.
ax = ax/norm(ax);
u = cross(ax, [0;0;1]); if norm(u)<1e-6, u = [1;0;0]; end, u = u/norm(u);
v = cross(ax, u);
w = 0.12;
C = [P+w*u+w*v, P-w*u+w*v, P-w*u-w*v, P+w*u-w*v];
patch('XData',C(1,:),'YData',C(2,:),'ZData',C(3,:), ...
      'FaceColor',[0.62 0.52 0.42],'FaceAlpha',0.5,'EdgeColor',[0.3 0.25 0.2]);
th = linspace(0,2*pi,41);
ring = P + rhole*(cos(th).*u + sin(th).*v);
plot3(ring(1,:),ring(2,:),ring(3,:),'-','Color',[0.1 0.1 0.1],'LineWidth',2.5);
end

% ======================================================================
function h = drawPeg(tip, ax, q4, rpeg, h)
% Disegna la vite (corpo lungo l'asse) con una tacca radiale che gira con q4
% per visualizzare l'avvitamento.
if isempty(tip)
    h = []; return;    % inizializzazione differita (primo frame)
end
ax = ax/norm(ax);
u = cross(ax, [0;0;1]); if norm(u)<1e-6, u = [1;0;0]; end, u = u/norm(u);
v = cross(ax, u);
Lp = 0.05;
a0 = tip - Lp*ax;                           % coda della vite (fuori dal foro)
X = [a0(1) tip(1)]; Y = [a0(2) tip(2)]; Z = [a0(3) tip(3)];
rad = rpeg*(cos(q4)*u + sin(q4)*v);         % tacca radiale (gira con q4)
m0 = a0 + rad; m1 = a0 - rad;
if isempty(h)
    h.body = plot3(X,Y,Z,'-','Color',[0.75 0.1 0.1],'LineWidth',7);
    h.tick = plot3([m0(1) m1(1)],[m0(2) m1(2)],[m0(3) m1(3)], ...
                   '-','Color',[0.95 0.9 0.2],'LineWidth',2.5);
else
    set(h.body,'XData',X,'YData',Y,'ZData',Z);
    set(h.tick,'XData',[m0(1) m1(1)],'YData',[m0(2) m1(2)],'ZData',[m0(3) m1(3)]);
end
end

% ======================================================================
function plotPeg(Qref, Qsim, TAU, dt, n1)
N = size(Qref,2); t = (0:N-1)*dt;
figure('Name','Task 9 - Andamenti','Color','w','Position',[1040 90 700 740]);

subplot(3,1,1);
plot(t, Qref(1:3,:)','--','LineWidth',1.1); hold on; set(gca,'ColorOrderIndex',1);
plot(t, Qsim(1:3,:)','-','LineWidth',1.4); grid on;
ylabel('q_{1..3} [rad]'); title('Giunti di posizionamento: riferimento (--) vs simulato (-)');
xline(n1*dt,'k:','avvitamento');

subplot(3,1,2);
plot(t, Qsim(4,:)/(2*pi),'LineWidth',1.6); grid on;
ylabel('giri'); title('Avvitamento: rotazione del 4o giunto (giri)');
xline(n1*dt,'k:');

subplot(3,1,3);
plot(t, TAU','LineWidth',1.3); grid on;
xlabel('t [s]'); ylabel('\tau [Nm]'); title('Coppie di giunto (controllo a coppia)');
legend('\tau_1','\tau_2','\tau_3','\tau_4 (spin)','Location','best');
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
