function objects = createObjects()
% Definisce gli oggetti della scena per il task di
% pick & place
%
% Tutte le posizioni sono espresse nel world frame
%
% OUTPUT
% objects-struct con campi :
%   .cube      -> geometria e stato del cubo
%   .pickPose  -> posa di pick
%   .placePose -> posa di place
%   .plot      -> limiti degli assi per la visualizzazione

% --- Cubo da manipolare ---
objects.cube.name = 'Cube';
objects.cube.side = 0.05;
objects.cube.color = [0.85 0.33 0.10];
objects.cube.mass = 0.2;

% Posizione di prelievo
objects.pickPose = [0.45; 0.10; 0.05];

% Posizione di deposito
% Volutamente lontana: la base mobile è costretta a rototraslare perchè
% il braccio altrimenti non arriva
objects.placePose = [0.95; 0.95; 0.05];

% Stato iniziale del cubo = posizione di pick
objects.cube.position = objects.pickPose;

% Altezza di "approccio" sopra ai punti di pick/place
objects.approachHeight = 0.15;

% --- Piano di appoggio  ---
objects.table.z = 0.0;      % quota del piano [m]

% --- Limiti di visualizzazione(calcolati affinchè i punti importanti (pick,place,ecc...))
%siano sempre inquadrati ----

keyPts = [ 0,                 0;                % origine base iniziale
           objects.pickPose(1),  objects.pickPose(2);
           objects.placePose(1), objects.placePose(2) ];
margin = 0.35;   % margine attorno ai punti

xmin = min(keyPts(:,1)) - margin;
xmax = max(keyPts(:,1)) + margin;
ymin = min(keyPts(:,2)) - margin;
ymax = max(keyPts(:,2)) + margin;

objects.plot.xlim = [xmin, xmax];
objects.plot.ylim = [ymin, ymax];
objects.plot.zlim = [0, 0.9];

end
