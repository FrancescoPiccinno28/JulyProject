function objects = createPushScene()
%ì Scena per il Task 5

% Le forze all'end-effector si traducono in coppie
% ai giunti tramite la trasposta dello Jacobiano.
%
% La base ha yaw = 0, così che le forze coincidano nei due frame

% --- Posa della base ---
objects.basePose = [0; 0; 0];

% --- Blocco mobile  ---
objects.block.size   = [0.14; 0.16; 0.20];
objects.block.mass   = 3.0;
objects.block.mu_s   = 0.50;        % coeff. attrito statico
objects.block.mu_k   = 0.35;        % coeff. attrito dinamico
objects.block.g      = 9.81;
objects.block.center0 = [0.45; 0.00; 0.10];  % centro iniziale
objects.block.color  = [0.80 0.55 0.20];

% Punto di contatto = faccia del blocco rivolta al robot (−x), a metà
% altezza
halfX = objects.block.size(1)/2;
objects.contact0 = objects.block.center0 - [halfX; 0; 0];  % [0.38;0;0.10]
objects.approachGap = 0.12;         % arretramento di pre-contatto

% --- Spinta desiderata ---
objects.push.dir      = [1; 0; 0];  % direzione della spinta
objects.push.distance = 0.50;       % spostamento del blocco

% --- Limite di coppia (per il calcolo di capacità di forza) ---
objects.tauLimit = 20.0;            % |tau| max ai giunti [Nm]

% --- Piano di terra ---
objects.ground.z = 0.0;

% --- Limiti di visualizzazione  ---
objects.plot.xlim = [-0.40, 1.35];
objects.plot.ylim = [-0.65, 0.65];
objects.plot.zlim = [0, 0.75];

end
