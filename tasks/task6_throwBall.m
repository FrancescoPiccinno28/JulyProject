function task6_throwBall()
% Task 6: il robot lancia una pallina in un cestino di cui
% conosce le coordinate.
%
%  planThrow: nota la pos. di rilascio e il bersaglio, si ricava
% la v0 velocità di rilascio necessaria




ensurePath();

fprintf('\n===== TASK 6: LANCIO NEL CESTINO =====\n');

% ------------------------------------------------------------------
% MODELLI
% ------------------------------------------------------------------
robot   = createRobotModel();
objects = createThrowScene();
arm     = robot.arm;
qb      = objects.basePose;
g       = objects.ball.g;
ikopts.tol = 1e-6; ikopts.maxIter = 300;

fprintf('Cestino (coordinate note): [%.2f %.2f], bordo z=%.2f m\n', ...
    objects.basket.center, objects.basket.rimZ);

% ------------------------------------------------------------------
% CONFIGURAZIONI CHIAVE
% ------------------------------------------------------------------
q_release = inverseKinematicsWorld(robot, qb, objects.releasePoint, robot.q0.arm, ikopts);
q_cock    = inverseKinematicsWorld(robot, qb, objects.cockPoint,   q_release, ikopts);
q_follow  = inverseKinematicsWorld(robot, qb, objects.followPoint, q_release, ikopts);

Trel = forwardKinematicsWorld(robot, qb, q_release);
pRelease = Trel(1:3,4);

% ------------------------------------------------------------------
% TARGETING BALISTICO: velocità di rilascio v0
% ------------------------------------------------------------------
tp = planThrow(pRelease, objects.target, objects.flightTime, g);
fprintf('Velocità'' di rilascio v0 = [%.2f %.2f %.2f] m/s (|v0|=%.2f, angolo=%.1f deg)\n', ...
    tp.v0, tp.speed, tp.angle);
fprintf('Tempo di volo=%.2f s, apice arco z=%.2f m\n', tp.T, tp.apexZ);

% ------------------------------------------------------------------
% CINEMATICA DIFFERENZIALE: velocita' di giunto al rilascio
% ------------------------------------------------------------------
J = geometricJacobian(arm, q_release);
Jv = J(1:3,:);
qdot_release = Jv \ tp.v0;
fprintf('Velocita'' di giunto al rilascio q_dot = [%.2f %.2f %.2f] rad/s\n', qdot_release);
fprintf('Verifica Jv*q_dot = v0: errore = %.2e m/s\n', norm(Jv*qdot_release - tp.v0));

% ------------------------------------------------------------------
% TIMELINE del braccio (caricamento, lancio, follow-through)
% ------------------------------------------------------------------
dt = 0.02;
Twind = 1.0; Tthrow = 0.45; Tfollow = 0.6; Thold = 0.3;

Q = []; QD = []; TIME = []; tg = 0;

% 1) caricamento: home -> cock (fermo agli estremi)
t = 0:dt:Twind; [Qs,QDs,~] = quinticTrajectory(robot.q0.arm, q_cock, Twind, t);
Q=[Q,Qs]; QD=[QD,QDs]; TIME=[TIME,tg+t]; tg=tg+Twind;

% 2) lancio: cock (fermo) -> release con velocità finale qdot_release
t = 0:dt:Tthrow;
[Qs,QDs,~] = quinticBoundary(q_cock, zeros(3,1), zeros(3,1), ...
                             q_release, qdot_release, zeros(3,1), Tthrow, t);
Q=[Q,Qs]; QD=[QD,QDs]; TIME=[TIME,tg+t];
tRelease = tg + Tthrow;             % istante di rilascio
tg = tRelease;

% 3) follow-through: release (con qdot_release) -> follow (fermo)
t = 0:dt:Tfollow;
[Qs,QDs,~] = quinticBoundary(q_release, qdot_release, zeros(3,1), ...
                             q_follow, zeros(3,1), zeros(3,1), Tfollow, t);
Q=[Q,Qs]; QD=[QD,QDs]; TIME=[TIME,tg+t]; tg=tg+Tfollow;

% 4) hold finale
t = 0:dt:Thold;
Q=[Q,repmat(q_follow,1,numel(t))]; QD=[QD,zeros(3,numel(t))];
TIME=[TIME,tg+t];

nStep = size(Q,2);

% Velocità dell'EE nel tempo (modulo) = |Jv(q) q_dot|
eeSpeed = zeros(1,nStep);
for i=1:nStep
    Ji = geometricJacobian(arm, Q(:,i));
    v = Ji(1:3,:)*QD(:,i);
    eeSpeed(i) = norm(v);
end
[~, iRel] = min(abs(TIME - tRelease));
fprintf('Velocita'' EE al rilascio (dalla traiettoria) = %.2f m/s (attesa |v0|=%.2f)\n', ...
    eeSpeed(iRel), tp.speed);

% ------------------------------------------------------------------
% MOTO DELLA PALLINA: prima del rilascio->solidale all'EE; dopo->proiettile.
% ------------------------------------------------------------------
ballPos = zeros(3,nStep);
tLandRel = tp.T;                       % tempo di volo dopo il rilascio
for i=1:nStep
    if TIME(i) <= tRelease
        Tee = forwardKinematicsWorld(robot, qb, Q(:,i));
        ballPos(:,i) = Tee(1:3,4);     % in mano
    else
        tf = TIME(i) - tRelease;
        if tf <= tLandRel
            ballPos(:,i) = pRelease + tp.v0*tf + [0;0;-0.5*g]*tf^2;  % volo
        else
            ballPos(:,i) = [objects.basket.center; ...
                            max(0,objects.basket.rimZ-objects.basket.depth)+objects.ball.radius];
        end
    end
end

% verifica canestro: dove passa la pallina all'istante di arrivo
Pimpact = pRelease + tp.v0*tLandRel + [0;0;-0.5*g]*tLandRel^2;
missDist = norm(Pimpact(1:2) - objects.basket.center);
fprintf('Punto di arrivo pallina = [%.3f %.3f %.3f]; scarto dal centro cestino = %.3f m ', ...
    Pimpact, missDist);
if missDist < objects.basket.radius
    fprintf('=> CANESTRO!\n');
else
    fprintf('=> fuori (raggio cestino %.2f m)\n', objects.basket.radius);
end

% ------------------------------------------------------------------
% ANIMAZIONE 3D
% ------------------------------------------------------------------
figure('Name','Task 6 - Lancio nel cestino','Color','w','Position',[100 100 940 640]);
setupFigureThrow(objects);
hScene = drawThrowScene(objects, ballPos(:,1), tp.arc);
hRobot = drawRobot(robot, qb, Q(:,1));

released = false;
for i=1:nStep
    hRobot = drawRobot(robot, qb, Q(:,i), hRobot);
    hScene = drawThrowScene(objects, ballPos(:,i), tp.arc, hScene);
    if ~released && TIME(i) > tRelease
        title(sprintf('Task 6 - RILASCIO! v_0 = %.2f m/s', tp.speed));
        released = true;
    end
    drawnow; pause(dt*0.6);
end
fprintf('Task completato.\n');

% ------------------------------------------------------------------
% GRAFICI
% ------------------------------------------------------------------
plotResultsThrow(TIME, QD, eeSpeed, tRelease, tp.speed);

end

% ======================================================================
function ensurePath()
if exist('createThrowScene','file')==2 && exist('planThrow','file')==2 && ...
   exist('quinticBoundary','file')==2
    return;
end
thisFile = mfilename('fullpath');
root = fileparts(fileparts(thisFile));
run(fullfile(root,'startup_project.m'));
end

% ======================================================================
function plotResultsThrow(TIME, QD, eeSpeed, tRelease, vTarget)
figure('Name','Task 6 - Cinematica del lancio','Color','w','Position',[1050 100 680 620]);

subplot(2,1,1);
plot(TIME, QD', 'LineWidth', 1.5); grid on; hold on;
xline(tRelease, 'k--', 'rilascio');
ylabel('$\dot{q}$ [rad/s]','Interpreter','latex');
title('Velocita'' di giunto (massime al rilascio)');
legend('\dot q_1','\dot q_2','\dot q_3','Location','best');

subplot(2,1,2);
plot(TIME, eeSpeed, 'LineWidth', 1.8); grid on; hold on;
xline(tRelease, 'k--', 'rilascio');
yline(vTarget, ':', '|v_0| target');
xlabel('t [s]'); ylabel('|v_{EE}| [m/s]');
title('Modulo della velocita'' dell''end-effector  (|v| = |J_v \dot q|)');

end
