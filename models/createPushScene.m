function objects = createPushScene()
% Scena Task 5: il robot preme/spinge un blocco con FORZA CONTROLLATA.
% Base fissa (yaw=0, forze uguali nei due frame). Il contatto e' elastico
% e la forza e' regolata in retroazione (vedi simulateForcePush).

% --- Base (fissa) ---
objects.basePose = [0; 0; 0];

% --- Blocco su piano con attrito di Coulomb ---
objects.block.size    = [0.14; 0.16; 0.20];
objects.block.mass    = 3.0;
objects.block.mu_s    = 0.50;        % attrito statico
objects.block.mu_k    = 0.35;        % attrito dinamico
objects.block.g       = 9.81;
objects.block.center0 = [0.45; 0.00; 0.10];
objects.block.color   = [0.80 0.55 0.20];

halfX = objects.block.size(1)/2;
objects.contact0 = objects.block.center0 - [halfX; 0; 0];  % faccia -x, z=0.10
objects.push.dir = [1; 0; 0];

% --- Contatto elastico e anello di forza ---
objects.contact.Ke = 3000;           % rigidezza di contatto [N/m]
objects.contact.ki = 0.05;           % guadagno integrale dell'anello di forza

% --- Profilo di forza desiderata (due livelli) ---
objects.force.F1  = 12;              % sotto lo spunto Fs=14.7 N (blocco fermo)
objects.force.F2  = 16;              % sopra lo spunto (il blocco si stacca)
objects.force.Tr  = 0.5;            % durata rampe
objects.force.Th1 = 0.5;            % tenuta a F1
objects.force.Th2 = 0.2;            % tenuta a F2
objects.force.dt  = 5e-4;           % passo della simulazione di contatto

% --- Limite di coppia (capacita' di forza) ---
objects.tauLimit = 20.0;            % |tau| max ai giunti [Nm]

objects.ground.z = 0.0;
objects.plot.xlim = [-0.40, 1.00];
objects.plot.ylim = [-0.55, 0.55];
objects.plot.zlim = [0, 0.75];
end
