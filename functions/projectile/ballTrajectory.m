function [p, v] = ballTrajectory(ball, t)
% Moto del proiettile
% Traiettoria conosciuta dal robot

% INPUT:
%   ball - struct con campi:
%           .L   posizione di lancio
%           .v0  velocita
%           .g  scalare gravita
%   t    - istante o vettore di istanti
%


t = t(:)';   % riga: t deve essere RIGA (1xN)
L  = ball.L(:);
v0 = ball.v0(:);
g  = ball.g;

n = numel(t);
p = L + v0*t + 0.5*[0;0;-g]*(t.^2);
v = v0 + [0;0;-g]*t;

if n == 1
    p = p(:); v = v(:);
end

end
