function objects = createNavScene()
% Ambiente di navigazione  per il Task 7.
% recinto chiuso
%

% --- Meta e partenze dimostrative ---
objects.goal = [1.10; 1.10];
objects.demoStarts = [ -1.15 -1.15;      % [x y] per riga
                       -1.15  1.15;
                        0.15 -1.15;
                        1.15 -1.15 ]';    % -> [2 x N]

% --- Oggetto  sulla piazzola ---
objects.cube.name  = 'Pacco';
objects.cube.side  = 0.10;
objects.cube.color = [0.85 0.55 0.20];
objects.cube.mass  = 0.5;
objects.pickPose   = [objects.goal; 0.05];
objects.cube.position = objects.pickPose;

% --- recinto   ---
th = 0.10;  a = 1.40;   % semi-lato interno del recinto
fb.x=[-a-th a+th]; fb.y=[-a-th -a]; fb.z=[0 0.50]; fb.type='fence'; fb.color=[0.40 0.35 0.30]; fb.name='Fence-S';
ft.x=[-a-th a+th]; ft.y=[ a a+th]; ft.z=[0 0.50]; ft.type='fence'; ft.color=[0.40 0.35 0.30]; ft.name='Fence-N';
fl.x=[-a-th -a];   fl.y=[-a-th a+th]; fl.z=[0 0.50]; fl.type='fence'; fl.color=[0.40 0.35 0.30]; fl.name='Fence-W';
fr.x=[ a a+th];    fr.y=[-a-th a+th]; fr.z=[0 0.50]; fr.type='fence'; fr.color=[0.40 0.35 0.30]; fr.name='Fence-E';

% --- muri interni  ---
w1.x=[-0.25 -0.10]; w1.y=[-a 0.45]; w1.z=[0 0.50];
w1.type='wall'; w1.color=[0.55 0.45 0.40]; w1.name='Wall-1';   % attaccato in basso, varco in alto
w2.x=[ 0.50  0.65]; w2.y=[-0.45 a]; w2.z=[0 0.50];
w2.type='wall'; w2.color=[0.55 0.45 0.40]; w2.name='Wall-2';   % attaccato in alto, varco in basso

objects.obstacles = [fb, ft, fl, fr, w1, w2];

objects.baseClear = 0.13;

% --- Pianificazione / griglia ---
objects.plan.res     = 0.10;
objects.plan.inflate = 0.13;
objects.plan.vbase   = 0.60;

objects.ground.z = 0.0;

% --- Limiti di visualizzazione (coincidono col recinto) ---
objects.plot.xlim = [-a-th, a+th];
objects.plot.ylim = [-a-th, a+th];
objects.plot.zlim = [0, 0.70];

end
