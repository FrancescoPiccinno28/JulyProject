function sol = planInterception(objects, robot)
% Pianifica l'intercettazione della palla in volo.
%
% determina un punto di cattura raggiungibile e afferrabile in tempo:
%
%   1) campiona la traiettoria della palla fino all'impatto al suolo;
%   2) scarta i punti non raggiungibile
%   3) per ogni istante candidato calcola la posa che la base dovrebbe
%      assumere (a distanza 'standoff' sotto/vicino al punto, rivolta
%      verso la palla) e il tempo necessario per raggiungerla;
%   4) e' AMMISSIBILE se il robot arriva in tempo (t_arrivo <= t_cattura)
%      e il braccio riesce a raggiungere il punto (IK convergente);
%   5) tra gli istanti ammissibili sceglie quello sul ramo DISCENDENTE
%      con il maggiore margine di tempo (cattura piu' comoda).
%
% OUTPUT:
%   sol - struct con:
%     .feasible  true/false
%     .tCatch    istante di cattura 
%     .Pcatch    punto di cattura 
%     .baseCatch posa base alla cattura 
%     .qCatch    configurazione braccio alla cattura 
%     .tLand     istante di impatto al suolo 
%     .arc       campioni [3xM] della traiettoria fino alla cattura (disegno)

ball = objects.ball;
g = ball.g;

% Tempo di volo fino al suolo (quota z=0)
v0z = ball.v0(3); Lz = ball.L(3);
disc = v0z^2 + 2*g*Lz;
tLand = (v0z + sqrt(max(disc,0))) / g;

% parametri di partenza
baseStart = robot.base.q0;          % [x;y;theta]
vbase = objects.robot.vbase;
standoff = objects.catch.standoff; %standoff dal punto di presa
margin = objects.catch.timeMargin;

% setup per l'inversa
ikopts.tol = 1e-6; ikopts.maxIter = 400;

%salto le posizioni nei primi millisecondi
ts = linspace(0.05, tLand, 200);

best = struct('feasible', false);
bestMargin = -inf;

for tk = ts

    [P, V] = ballTrajectory(ball, tk);
    %salta se la palla è troppo pbassa/alta
    if P(3) < objects.catch.zMin || P(3) > objects.catch.zMax, continue; end

    % versore della base (rivolto verso la palla)
    u = P(1:2) - baseStart(1:2);
    if norm(u) < 1e-6, u = [1;0]; else, u = u/norm(u); end %caso limite: palla sopra al robot (esattamente)

    %posas base: arretrata di standoff e con direzione u
    baseXY = P(1:2) - standoff*u;
    yaw = atan2(u(2), u(1));
    baseCatch = [baseXY; yaw];

    % Tempo per raggiungere la posa base
    D = norm(baseCatch(1:2) - baseStart(1:2));
    tArrive = D / vbase;
    if tArrive > tk - margin, continue; end     % non arriva in tempo

    % Controllo se il braccio arriva con l'IK
    [qk, info] = inverseKinematicsWorld(robot, baseCatch, P, robot.q0.arm, ikopts);
    if ~info.converged || info.err > 5e-3, continue; end

    % Preferisco quando palla scende (Vz<0) e quota di cattura vicina al zTarget
    descending = V(3) < 0;
    score = -abs(P(3) - objects.catch.zTarget) + 1.0*descending;
    if score > bestMargin
        bestMargin = score;
        best.feasible = true;
        best.tCatch = tk;
        best.Pcatch = P;
        best.baseCatch = baseCatch;
        best.qCatch = qk;
    end
end

%disegno traiettoria
best.tLand = tLand;
if best.feasible
    arcT = linspace(0, best.tCatch, 60);
    best.arc = ballTrajectory(ball, arcT);
else
    best.arc = ballTrajectory(ball, linspace(0, tLand, 60));
end

sol = best;

end
