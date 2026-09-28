function objects = createProjectileScene()
% Scena per il Task 4
%

% --- Palla  ---
objects.ball.radius = 0.05;
objects.ball.color  = [0.90 0.20 0.15];
objects.ball.g      = 9.81;

% Lancio da un lato, verso la zona del robot.
% Velocità iniziale tale che l'arco arrivi in discesa nella fascia afferrabile vicino al robot,
%dandogli il tempo di avvicinarsi

objects.ball.L  = [2.60; -0.90; 0.20];      % posizione di lancio
objects.ball.v0 = [-1.88; 1.25; 4.96];

% --- Parametri di cattura ---
objects.catch.zMin      = 0.25;   % quota minima afferrabile
objects.catch.zMax      = 0.55;   % quota massima afferrabile
objects.catch.zTarget   = 0.45;   % quota di cattura preferita
objects.catch.standoff  = 0.42;   % distanza base-punto (orizz.)
objects.catch.timeMargin = 0.25;  % margine di tempo per il braccio

% --- Robot ---
objects.robot.vbase = 1.50;       % velocita' base per l'intercettazione

% --- Piano di terra ---
objects.ground.z = 0.0;

% --- Limiti di visualizzazione ---
objects.plot.xlim = [-1.0, 3.0];
objects.plot.ylim = [-1.4, 1.4];
objects.plot.zlim = [0, 1.7];

end
