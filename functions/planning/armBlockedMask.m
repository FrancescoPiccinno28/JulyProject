function mask = armBlockedMask(robot, objects, grid, qArm, margin)
% Maschera collisione BRACCIO per la navigazione.
% mask(r,c,a) = true se, con la base nella cella (r,c) orientata nella
% direzione dell'azione a (8 mosse), i link del braccio (posa qArm) toccano
% un ostacolo (clearance < margin). Campiona i link nel mondo e usa la
% distanza punto--AABB, come clearanceRobotObstacles.

[ny, nx] = size(grid.occ);
dR = [-1 -1 -1  0 0  1 1 1];
dC = [-1  0  1 -1 1 -1 0 1];
mask = false(ny, nx, 8);

for r = 1:ny
    for c = 1:nx
        if grid.occ(r,c), continue; end         % celle della base gia' escluse
        x = grid.xs(c); y = grid.ys(r);
        for a = 1:8
            yaw = atan2(dR(a), dC(a));           % base rivolta verso la marcia
            if armHit(robot, objects, [x; y; yaw], qArm, margin)
                mask(r,c,a) = true;
            end
        end
    end
end
end

% ----------------------------------------------------------------------
function hit = armHit(robot, objects, qb, q, margin)
% true se un punto dei link del braccio entra entro 'margin' da un ostacolo
[~, Tall] = forwardKinematicsWorld(robot, qb, q);
nf = numel(Tall);
P = zeros(3, nf);
for i = 1:nf, P(:,i) = Tall{i}(1:3,4); end
hit = false;
for s = 1:nf-1                                   % segmenti = link del braccio
    for t = 0:0.1:1
        p = P(:,s)*(1-t) + P(:,s+1)*t;
        for k = 1:numel(objects.obstacles)
            ob = objects.obstacles(k);
            lo = [ob.x(1); ob.y(1); ob.z(1)];
            hi = [ob.x(2); ob.y(2); ob.z(2)];
            d = norm(max([0;0;0], max(lo - p, p - hi)));
            if d < margin, hit = true; return; end
        end
    end
end
end
