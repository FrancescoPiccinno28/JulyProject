function h = drawRobot(robot, qb, q, h)
% Disegna il robot mobile manipolatore 
%
% Disegna la base mobile come un parallelepipedo e il braccio
% come una spezzata tra le origini dei frame, calcolate con la cin. diretta
% nel world frame
%


if nargin < 4, h = []; end

% --- Cinematica  nel frame world---
[T_ee_world, T_all_world, T_wb] = forwardKinematicsWorld(robot, qb, q);

% Origini dei frame del braccio nel world frame
n = numel(T_all_world);
P = zeros(3, n);
for i = 1:n
    P(:,i) = T_all_world{i}(1:3, 4);
end

% Vertici della base  nel world frame
V = baseVertices(robot.base, qb);

if isempty(h)
    hold on;
    % Base mobile 
    h.base = patch('Vertices', V.verts, 'Faces', V.faces, ...
        'FaceColor', [0.2 0.4 0.8], 'FaceAlpha', 0.6, ...
        'EdgeColor', [0.1 0.1 0.3]);
    % Segmenti del braccio
    h.links = plot3(P(1,:), P(2,:), P(3,:), '-', ...
        'LineWidth', 4, 'Color', [0.2 0.2 0.2]);
    % Giunti
    h.joints = plot3(P(1,:), P(2,:), P(3,:), 'o', ...
        'MarkerSize', 8, 'MarkerFaceColor', [0.9 0.7 0.1], ...
        'MarkerEdgeColor', 'k');
    % End-effector
    h.ee = plot3(T_ee_world(1,4), T_ee_world(2,4), T_ee_world(3,4), ...
        'p', 'MarkerSize', 14, 'MarkerFaceColor', [0.8 0.1 0.1], ...
        'MarkerEdgeColor', 'k');
else
    %aggiornamento delle posizioni per il render del fotogramma
    set(h.base, 'Vertices', V.verts);
    set(h.links, 'XData', P(1,:), 'YData', P(2,:), 'ZData', P(3,:));
    set(h.joints, 'XData', P(1,:), 'YData', P(2,:), 'ZData', P(3,:));
    set(h.ee, 'XData', T_ee_world(1,4), ...
              'YData', T_ee_world(2,4), ...
              'ZData', T_ee_world(3,4));
end

h.T_ee = T_ee_world;
h.T_wb = T_wb;

end

% ----------------------------------------------------------------------
function V = baseVertices(base, qb)
% Ricava vertici e facce della base ruotati e traslati nel world
[R, p] = basePoseToRT(qb);

lx = base.length/2;
ly = base.width/2;
lz = base.height;

local = [ -lx -ly 0;
           lx -ly 0;
           lx  ly 0;
          -lx  ly 0;
          -lx -ly lz;
           lx -ly lz;
           lx  ly lz;
          -lx  ly lz ]';

% Rototraslazione nel world
world = R*local + p;
V.verts = world';

% Facce del box
V.faces = [1 2 3 4;   
           5 6 7 8;   
           1 2 6 5;
           2 3 7 6;
           3 4 8 7;
           4 1 5 8];
end
