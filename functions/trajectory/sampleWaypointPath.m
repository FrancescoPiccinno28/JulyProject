function [QB, TIME] = sampleWaypointPath(Wp, dt, speed)
% Campiona una spezzata di pose-waypoint a velocita' costante sul piano XY.

% Moto continuo, non si ferma ai waypoint intermedi
%
% INPUT:
%   Wp    - pose-waypoint [d x K]
%   dt    - passo di campionamento [s]
%   speed - velocita' planare [m/s]
%
% OUTPUT:
%   QB    - pose campionate [d x N]
%   TIME  - istanti [1 x N]

d = size(Wp,1); K = size(Wp,2);
if K < 2
    QB = Wp; TIME = 0; return;
end

%calcolo l'ascissa curvilinea basandomi su x e y
xy = Wp(1:2, :)';
seg = sqrt(sum(diff(xy,1,1).^2, 2));      % lunghezze segmenti [K-1 x 1]
cum = [0; cumsum(seg)];                    %distanza progressica
Ltot = cum(end);
%Se lunghezza è circa nulla, il robot è fermo
if Ltot < 1e-9
    QB = Wp(:,1); TIME = 0; return;
end

tEnd = Ltot / speed;
TIME = 0:dt:tEnd;
N = numel(TIME);
QB = zeros(d, N);

for i = 1:N
    %distanza percorsa all'istante corrente (saturata alla fine del
    %percorso)
    di = min(TIME(i)*speed, Ltot);
    %Trovo il segmento in cui ricade la distanza di
    k = find(cum <= di, 1, 'last');
    if k >= K, k = K-1; end

    %Coefficiente di interpol. lineare nel tratto corrente
    if seg(k) < 1e-9, a = 0; else, a = (di - cum(k))/seg(k); end

    %Interpolo linearmente tutte le componenti della posa
    QB(:,i) = Wp(:,k)*(1-a) + Wp(:,k+1)*a;
end

end
