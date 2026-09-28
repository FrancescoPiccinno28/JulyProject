function objects = createObstacleScene()
% Scena per il Task 3
%

% ostacoli verticali(muri) e orizzontali(trave)-->evita ''scorciatoia'' col braccio alzato
% Ogni ostacolo e' un parallelepipedo (AABB) con campi:
%   .x=[xmin xmax] .y=[ymin ymax] .z=[zmin zmax] .type .color .name

% --- Cubo ---
objects.cube.name  = 'Cube';
objects.cube.side  = 0.05;
objects.cube.color = [0.85 0.33 0.10];
objects.cube.mass  = 0.2;

% --- Pick e place ---
objects.pickPose  = [-0.60; -0.80; 0.025];
objects.placePose = [-0.60;  1.00; 0.025];
objects.cube.position = objects.pickPose;
objects.approachHeight = 0.10;

% --- Pose consigliate della base per pick e place ---
objects.basePick  = [-0.60; -1.05;  pi/2];   % rivolta verso il pick (+y)
objects.basePlace = [-0.60;  1.25; -pi/2];   % rivolta verso il place (-y)

% --- Ostacoli ---
o1.x=[-1.00 0.30]; o1.y=[-0.05 0.05]; o1.z=[0 0.40];
o1.type='wall'; o1.color=[0.55 0.45 0.40]; o1.name='Wall-1';
o2.x=[-0.30 1.30]; o2.y=[0.60 0.70]; o2.z=[0 0.40];
o2.type='wall'; o2.color=[0.55 0.45 0.40]; o2.name='Wall-2';
o3.x=[0.30 1.30]; o3.y=[-0.25 0.25]; o3.z=[0.55 0.67];
o3.type='beam'; o3.color=[0.35 0.40 0.55]; o3.name='Overhead-Beam';

objects.obstacles = [o1, o2, o3];

%soglia di quota sotto la quale un ostacolo blocca la base (per i muri è z= 0, per la trave z=0.3)

objects.baseClear = 0.15;

% --- Parametri di pianificazione della base ---
objects.plan.res     = 0.05;   % risoluzione griglia [m]
objects.plan.inflate = 0.18;   % margine di sicurezza (raggio robot) [m]
objects.plan.vbase   = 0.50;   % velocità

% --- Vincolo di altezza del braccio in transito (sotto la trave) ---
objects.armCeiling = objects.obstacles(3).z(1) - 0.03; % ~0.52 m

% --- Piano di terra ---
objects.ground.z = 0.0;

% --- Limiti di visualizzazione ---
objects.plot.xlim = [-1.05, 1.35];
objects.plot.ylim = [-1.20, 1.40];
objects.plot.zlim = [0, 0.80];

end
