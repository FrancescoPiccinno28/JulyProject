function base = createBaseModel()
% Definisce il modello della base mobile 
%

%   - x, y  : posizione del centro della base nel piano 
%   - theta : orientamento della base attorno all'asse z [rad]
%
% Il braccio e' montato su un punto  rialzato rispetto al
% piano della base  e centrato rispetto al telaio.

base.name = 'MobileBase';

% --- Geometria del telaio  ---
base.length = 0.20;   % dimensione lungo l'asse x 
base.width  = 0.16;   % dimensione lungo l'asse y 
base.height = 0.10;   % altezza

% Punto di attacco del braccio
base.mount_height = base.height;
base.mount_offset = [0; 0; base.mount_height];

% --- Parametri cinematici delle ruote---
base.wheel_radius = 0.04;   % raggio 
base.wheel_base   = 0.13;   % interasse 

% Posa iniziale [x; y; theta]
base.q0 = [0; 0; 0];

% Massa del telaio 
base.m = 5.0;

end
