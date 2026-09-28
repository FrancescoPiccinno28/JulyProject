function qb_target = planBasePose(place_xy, from_xy, standoff)
% Calcola la posa target  per la base mobile
% tale place_xy sia raggiungibile dal braccio.
%
% Posiziono la base a distanza 'standoff' dal punto di deposito,
% lungo la direzione congiunge punto di provenienza e deposito. L'orientamento guarda il punto

%
% Cosi' l'asse x del frame della base (direzione naturale di lavoro del
% braccio, con q1 = 0) punta verso il punto di deposito, e la distanza
% residua da coprire con il braccio e' pari a 'standoff'.
%
% INPUT:
%   place_xy - punto di deposito
%   from_xy  - posizione  di partenza
%   standoff - distanza a cui fermare il centro della base
%


place_xy = place_xy(:);
from_xy  = from_xy(:);

% dir = vettore che congiunge i 2 punti
dir = place_xy - from_xy;
if norm(dir) < 1e-9
    dir = [1; 0];   % direzione di default se i punti coincidono
end
%normalizzo il vettore
u = dir / norm(dir);

% arretro di standoff
xy = place_xy - standoff * u;

%allineo con la dir. di arrivo
theta = atan2(u(2), u(1));

%posa target
qb_target = [xy; theta];

end
