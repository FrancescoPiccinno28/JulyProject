function Wp = pathToBaseWaypoints(P2, yawStart, yawEnd)
%Converte un percorso planare in waypont per la base del robot

% L'orientamento di ogni waypoint segue la direzione del percorso.
% Al punto di inizio e fine si impone l'orientamento'
% Gli angoli vengono resi continui (unwrap) per un'interpolazione fluida.
%

K = size(P2, 1);
Wp = zeros(3, K);
Wp(1:2, :) = P2';

for k = 1:K
    if k < K
        th = atan2(P2(k+1,2)-P2(k,2), P2(k+1,1)-P2(k,1));
    else
        th = Wp(3, k-1);
    end
    Wp(3, k) = th;
end

% Estremi imposti
Wp(3, 1)   = yawStart;
Wp(3, end) = yawEnd;

% Continuita' angolare
Wp(3, :) = unwrap(Wp(3, :));

end
