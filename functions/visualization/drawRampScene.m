function h = drawRampScene(objects, cubePos, h)
% Disegna  la scena del Task 2
%

if nargin < 3, h = []; end
if nargin < 2 || isempty(cubePos), cubePos = objects.cube.position; end
cubePos = cubePos(:);

Vc = boxVertices(cubePos, objects.cube.side*[1 1 1]/2);

if isempty(h)
    hold on;

    yH = objects.ramp.yHalf;
    x0 = objects.ramp.x0;  x1 = objects.ramp.x1;
    zT = objects.ramp.zTop;
    xEnd = objects.platform.x1;

    % --- Pavimento(fino all'inizio rampa) ---
    xl = objects.plot.xlim;
    patch('XData', [xl(1) x0 x0 xl(1)], 'YData', [-yH -yH yH yH], ...
        'ZData', [0 0 0 0], 'FaceColor', [0.85 0.85 0.85], ...
        'FaceAlpha', 0.45, 'EdgeColor', [0.6 0.6 0.6]);

    % --- Rampa inclinata  ---
    patch('XData', [x0 x1 x1 x0], 'YData', [-yH -yH yH yH], ...
        'ZData', [0 zT zT 0], 'FaceColor', [0.80 0.70 0.55], ...
        'FaceAlpha', 0.9, 'EdgeColor', [0.4 0.3 0.2]);

    % --- Ripiano orizzontale in cima ---
    patch('XData', [x1 xEnd xEnd x1], 'YData', [-yH -yH yH yH], ...
        'ZData', [zT zT zT zT], 'FaceColor', [0.75 0.78 0.82], ...
        'FaceAlpha', 0.9, 'EdgeColor', [0.4 0.4 0.5]);

    % --- Piedistallo (base sopraelevata) ---
    pc = [objects.pedestal.x; objects.pedestal.y; ...
          (objects.pedestal.baseZ + objects.pedestal.topZ)/2];
    ph = [objects.pedestal.half; objects.pedestal.half; ...
          objects.pedestal.height/2];
    Vp = boxVertices(pc, ph);
    patch('Vertices', Vp.verts, 'Faces', Vp.faces, ...
        'FaceColor', objects.pedestal.color, 'FaceAlpha', 0.95, ...
        'EdgeColor', 'k');

    % --- Cubo ---
    h.cube = patch('Vertices', Vc.verts, 'Faces', Vc.faces, ...
        'FaceColor', objects.cube.color, 'FaceAlpha', 0.95, ...
        'EdgeColor', 'k');

    % --- Marcatori ed etichette pick/place ---
    p = objects.pickPose; pl = objects.placePose;
    plot3(p(1), p(2), p(3), 'gs', 'MarkerSize', 12, 'LineWidth', 2);
    plot3(pl(1), pl(2), pl(3), 'rx', 'MarkerSize', 14, 'LineWidth', 2);
    text(p(1), p(2), p(3)+0.04, ' PICK', 'Color', [0 0.5 0], ...
        'FontWeight', 'bold');
    text(pl(1), pl(2), pl(3)+0.04, ' PLACE', 'Color', [0.7 0 0], ...
        'FontWeight', 'bold');
else
    set(h.cube, 'Vertices', Vc.verts);
end

end

% ----------------------------------------------------------------------
function V = boxVertices(c, hs)

c = c(:); hs = hs(:);
local = [ -hs(1) -hs(2) -hs(3);
           hs(1) -hs(2) -hs(3);
           hs(1)  hs(2) -hs(3);
          -hs(1)  hs(2) -hs(3);
          -hs(1) -hs(2)  hs(3);
           hs(1) -hs(2)  hs(3);
           hs(1)  hs(2)  hs(3);
          -hs(1)  hs(2)  hs(3) ]';
V.verts = (local + c)';
V.faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
end
