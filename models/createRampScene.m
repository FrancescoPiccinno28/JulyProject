function objects = createRampScene()
% Scena per il Task 2

% Movimento:
%   - da x0 a x1 il piano sale con inclinazione 'angle'
%   - oltre x1 c'e' un piano orizzontale alla quota zTop
%   - sul piano  alto, si trova un piedistallo (base sopraelevata) sulla cui
%     sommita' va depositato il blocco
%
% Restituisce una struttura 'objects' con: cube, pickPose, placePose,
% ground, ramp, platform, pedestal e i limiti di disegno .

objects.cube.name  = 'Cube';
objects.cube.side  = 0.05;
objects.cube.color = [0.85 0.33 0.10];
objects.cube.mass  = 0.2;

% --- Rampa  ---
objects.ramp.x0    = 0.70;             % inizio rampa
objects.ramp.x1    = 1.40;             % fine rampa
objects.ramp.angle = deg2rad(18);      % inclinazione
objects.ramp.yHalf = 0.35;             % semi-larghezza (per il disegno)
objects.ramp.zTop  = (objects.ramp.x1 - objects.ramp.x0) * tan(objects.ramp.angle);

% --- Ripiano orizzontale in cima ---
objects.platform.x1 = 2.30;            % fine ripiano
objects.platform.z  = objects.ramp.zTop;

% --- Piedistallo ---
objects.pedestal.x      = 1.95;        % centro (x)
objects.pedestal.y      = 0.00;        % centro (y)
objects.pedestal.half   = 0.07;        % semi-lato
objects.pedestal.baseZ  = objects.platform.z;             % appoggio sul ripiano
objects.pedestal.height = 0.18;                            % altezza piedistallo
objects.pedestal.topZ   = objects.platform.z + 0.18;      % quota sommità
objects.pedestal.color  = [0.45 0.45 0.5];

% --- Pavimento ---
objects.ground.z = 0.0;

% --- Pose di pick  e place  ---
objects.pickPose  = [0.40; 0.00; objects.ground.z + objects.cube.side/2];
objects.placePose = [objects.pedestal.x; objects.pedestal.y; ...
                     objects.pedestal.topZ + objects.cube.side/2];

objects.cube.position = objects.pickPose;

% Altezza di approccio verticale sopra pick/place
objects.approachHeight = 0.12;

% --- Limiti di visualizzazione  ---
objects.plot.xlim = [-0.30, objects.platform.x1 + 0.20];
objects.plot.ylim = [-0.70, 0.70];
objects.plot.zlim = [0, objects.placePose(3) + 0.20];

end
