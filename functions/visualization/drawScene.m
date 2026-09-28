function h = drawScene(objects, cubePos, h)
% Disegnala scena: il piano di appoggio e il
% cubo da manipolare.

if nargin < 3, h = []; end
if nargin < 2 || isempty(cubePos), cubePos = objects.cube.position; end
cubePos = cubePos(:);

s = objects.cube.side;
V = cubeVertices(cubePos, s);

if isempty(h)
    hold on;
    % Piano di appoggio: copre l'intera area di visualizzazione

    xl = objects.plot.xlim;
    yl = objects.plot.ylim;
    z  = objects.table.z;
    h.table = patch('XData', [xl(1) xl(2) xl(2) xl(1)], ...
        'YData', [yl(1) yl(1) yl(2) yl(2)], ...
        'ZData', [z z z z], 'FaceColor', [0.85 0.85 0.85], ...
        'FaceAlpha', 0.5, 'EdgeColor', [0.6 0.6 0.6]);
    % Cubo
    h.cube = patch('Vertices', V.verts, 'Faces', V.faces, ...
        'FaceColor', objects.cube.color, 'FaceAlpha', 0.95, ...
        'EdgeColor', 'k');
    % Marcatori pick / place
    p = objects.pickPose; pl = objects.placePose;
    plot3(p(1), p(2), objects.table.z, 'gs', 'MarkerSize', 12, ...
        'LineWidth', 2);
    plot3(pl(1), pl(2), objects.table.z, 'rx', 'MarkerSize', 14, ...
        'LineWidth', 2);
    % Etichette dei due punti
    text(p(1), p(2), objects.table.z+0.02, ' PICK', 'Color', [0 0.5 0], ...
        'FontWeight', 'bold');
    text(pl(1), pl(2), objects.table.z+0.02, ' PLACE', 'Color', [0.7 0 0], ...
        'FontWeight', 'bold');
else
    % aggiornamento dei vertici per non ridisegnare il tavolo
    set(h.cube, 'Vertices', V.verts);
end

end

% ----------------------------------------------------------------------
function V = cubeVertices(c, s)

hs = s/2;
local = [ -hs -hs -hs;
           hs -hs -hs;
           hs  hs -hs;
          -hs  hs -hs;
          -hs -hs  hs;
           hs -hs  hs;
           hs  hs  hs;
          -hs  hs  hs ]';
world = local + c;
V.verts = world';
V.faces = [1 2 3 4;
           5 6 7 8;
           1 2 6 5;
           2 3 7 6;
           3 4 8 7;
           4 1 5 8];
end
