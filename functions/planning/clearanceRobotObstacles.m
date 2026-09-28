function [dmin, hit] = clearanceRobotObstacles(robot, qb, q, objects)
%  Distanza minima (clearance) tra il robot e gli ostacoli 3D della scena.
%
% Ogni ostacolo e' un parallelepipedo allineato agli assi (AABB). Il
% robot viene campionato con punti lungo i link del braccio e lungo gli
% spigoli della base; per ciascun punto si calcola la distanza dagli ostacoli
%
% OUTPUT:
%   dmin - clearance minima
%   hit  - nome dell'ostacolo piu' vicino
%


%uso forward.. per ottenere pos. globale di tutti i giunti
% poi interpolo 11 punti per ogni segmento
[~, Tall] = forwardKinematicsWorld(robot, qb, q);
nf = numel(Tall);
armPts = [];
Porig = zeros(3, nf);
for i = 1:nf, Porig(:,i) = Tall{i}(1:3,4); end
for s = 1:nf-1
    for t = 0:0.1:1
        armPts(:, end+1) = Porig(:,s)*(1-t) + Porig(:,s+1)*t; %#ok<AGROW>
    end
end

% Punti campione del telaio della base (8 vertici)
Vb = baseBoxVertices(robot.base, qb);
pts = [armPts, Vb];


dmin = inf; hit = '';
for k = 1:numel(objects.obstacles)
    ob = objects.obstacles(k);
    lo = [ob.x(1); ob.y(1); ob.z(1)];
    hi = [ob.x(2); ob.y(2); ob.z(2)];
    for j = 1:size(pts,2)
        p = pts(:,j);
        d = norm(max([0;0;0], max(lo - p, p - hi)));
        if d < dmin
            dmin = d; hit = ob.name;
        end
    end
end

end

% ----------------------------------------------------------------------
function V = baseBoxVertices(base, qb)
[R, p] = basePoseToRT(qb);
lx = base.length/2; ly = base.width/2; lz = base.height;
local = [ -lx -ly 0;  lx -ly 0;  lx  ly 0; -lx  ly 0;
          -lx -ly lz;  lx -ly lz;  lx  ly lz; -lx  ly lz ]';
V = R*local + p;
end
