function [QB, TIME] = baseWaypointTrajectory(Wp, segT, dt)
% Traiettoria della base; sequenza
% di pose-waypoint, con profilo quintico su ciascun segmento.
%
% funziona sia per posa a 3 che 6 parametri (task1/task2)
%
% 
%   Wp - matrice delle K pose-waypoint (colonne)
%   segT - durata dei segmenti
%   dt - passo di campionamento 
%



K = size(Wp, 2);

%se segT è scalare (durata unica), la replico per ogni tratto
if isscalar(segT)
    segT = repmat(segT, 1, K-1);
end

QB = [];
TIME = [];
t0 = 0;

for k = 1:K-1
    t = 0:dt:segT(k);
    [Qs, ~, ~] = quinticTrajectory(Wp(:,k), Wp(:,k+1), segT(k), t);

    % evita di duplicare il campione di giunzione (dal secondo tratto in
    % poi
    if k > 1        
        Qs = Qs(:, 2:end);
        t  = t(2:end);
    end
    QB   = [QB, Qs];          % pose campionate
    TIME = [TIME, t0 + t];    % istanti temporali
    t0 = t0 + segT(k);
end

end
