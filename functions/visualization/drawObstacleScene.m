function h = drawObstacleScene(objects, cubePos, basePath, h)
% Disegna (o aggiorna) la scena del Task 3: pavimento, ostacoli ( percorso pianificato
% della base e cubo. Solo il cubo si aggiorna a ogni frame.
%
% INPUT:
%   objects - scena 
%   cubePos  - posizione corrente del centro del cubo 
%   basePath - [K x 2] percorso pianificato della base (o [] )
%   h  - (opzionale) handle grafici per aggiornamento
%
% OUTPUT:
%   h        - struct con handle (cube, ...).

if nargin < 4, h = []; end
if nargin < 3, basePath = []; end
if nargin < 2 || isempty(cubePos), cubePos = objects.cube.position; end
cubePos = cubePos(:);

Vc = boxVerts(cubePos, objects.cube.side*[1 1 1]/2);

if isempty(h)
    hold on;

    %  PAvimento
    xl = objects.plot.xlim; yl = objects.plot.ylim;
    patch('XData',[xl(1) xl(2) xl(2) xl(1)], 'YData',[yl(1) yl(1) yl(2) yl(2)], ...
        'ZData',[0 0 0 0], 'FaceColor',[0.9 0.9 0.9], 'FaceAlpha',0.4, ...
        'EdgeColor',[0.7 0.7 0.7]);

    % Ostacoli (muri e trave)
    for k = 1:numel(objects.obstacles)
        ob = objects.obstacles(k);
        c = [mean(ob.x); mean(ob.y); mean(ob.z)];
        hs = [diff(ob.x); diff(ob.y); diff(ob.z)]/2;
        V = boxVerts(c, hs);
        alpha = 0.9; if strcmp(ob.type,'beam'), alpha = 0.55; end
        patch('Vertices', V.verts, 'Faces', V.faces, ...
            'FaceColor', ob.color, 'FaceAlpha', alpha, 'EdgeColor', 'k');
    end

    % Traccia del percorso della base a terra
    if ~isempty(basePath)
        plot3(basePath(:,1), basePath(:,2), ...
            0.005*ones(size(basePath,1),1), '-', ...
            'Color',[0.1 0.5 0.9], 'LineWidth', 2);
        plot3(basePath(:,1), basePath(:,2), ...
            0.005*ones(size(basePath,1),1), '.', ...
            'Color',[0.1 0.5 0.9], 'MarkerSize', 10);
    end

    % Cubo
    h.cube = patch('Vertices', Vc.verts, 'Faces', Vc.faces, ...
        'FaceColor', objects.cube.color, 'FaceAlpha', 0.95, 'EdgeColor','k');

    % Marcatori pick/place
    p = objects.pickPose; pl = objects.placePose;
    plot3(p(1),p(2),p(3),'gs','MarkerSize',12,'LineWidth',2);
    plot3(pl(1),pl(2),pl(3),'rx','MarkerSize',14,'LineWidth',2);
    text(p(1),p(2),p(3)+0.05,' PICK','Color',[0 0.5 0],'FontWeight','bold');
    text(pl(1),pl(2),pl(3)+0.05,' PLACE','Color',[0.7 0 0],'FontWeight','bold');
else
    set(h.cube, 'Vertices', Vc.verts);
end

end

% ----------------------------------------------------------------------
function V = boxVerts(c, hs)
c = c(:); hs = hs(:);
local = [ -hs(1) -hs(2) -hs(3);  hs(1) -hs(2) -hs(3);
           hs(1)  hs(2) -hs(3); -hs(1)  hs(2) -hs(3);
          -hs(1) -hs(2)  hs(3);  hs(1) -hs(2)  hs(3);
           hs(1)  hs(2)  hs(3); -hs(1)  hs(2)  hs(3) ]';
V.verts = (local + c)';
V.faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
end
