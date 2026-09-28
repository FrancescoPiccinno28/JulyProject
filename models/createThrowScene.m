function objects = createThrowScene()
% Scena per il Task 6

% --- Base ---
objects.basePose = [0; 0; 0];

% --- Pallina ---
objects.ball.radius = 0.035;
objects.ball.color  = [0.90 0.35 0.10];
objects.ball.g      = 9.81;
objects.ball.mass   = 0.15;

% --- Punti chiave del braccio (cartesiani, world) ---
objects.releasePoint = [0.32; 0.05; 0.32];
objects.cockPoint    = [0.10; 0.03; 0.22];   % posizione "caricata"
objects.followPoint  = [0.34; 0.05; 0.55];   % fine-corsa (follow-through)

% --- Cestino (coordinate note) ---
objects.basket.center = [1.30; 0.25];        % (x,y) del cestino
objects.basket.rimZ   = 0.22;                % quota del bordo
objects.basket.radius = 0.14;                % raggio del cerchio
objects.basket.depth  = 0.18;                % profondità del cesto
objects.basket.color  = [0.20 0.45 0.75];

% Bersaglio = centro del cestino alla quota del bordo
objects.target = [objects.basket.center; objects.basket.rimZ];

% --- Parametro di lancio ---
objects.flightTime = 0.70;                   % tempo di volo desiderato

% --- Piano di terra ---
objects.ground.z = 0.0;

% --- Limiti di visualizzazione ---
objects.plot.xlim = [-0.40, 1.70];
objects.plot.ylim = [-0.55, 0.75];
objects.plot.zlim = [0, 0.95];

end
