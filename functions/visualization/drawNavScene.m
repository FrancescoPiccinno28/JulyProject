function h = drawNavScene(objects, h)
% Disegna la scena di navigazione del Task 7: pavimento
% ostacoli (muri e scaffali) e punto di arriva
%
% INPUT:
%   objects - scena (createNavScene.m)
%   h       - (opz.) handle; se la scena è già disegnata, non ridisegna.

if nargin < 2, h = []; end
if ~isempty(h), return; end

hold on;

% Pavimento grigio chiaro
xl = objects.plot.xlim; yl = objects.plot.ylim;
patch('XData',[xl(1) xl(2) xl(2) xl(1)], 'YData',[yl(1) yl(1) yl(2) yl(2)], ...
    'ZData',[0 0 0 0], 'FaceColor',[0.92 0.92 0.92], 'FaceAlpha',0.4, ...
    'EdgeColor',[0.7 0.7 0.7]);

% Ostacoli (muri e scaffali)
for k = 1:numel(objects.obstacles)
    ob = objects.obstacles(k);
    c = [mean(ob.x); mean(ob.y); mean(ob.z)];
    hs = [diff(ob.x); diff(ob.y); diff(ob.z)]/2;
    V = boxVerts(c, hs);
    patch('Vertices', V.verts, 'Faces', V.faces, ...
        'FaceColor', ob.color, 'FaceAlpha', 0.9, 'EdgeColor', 'k');
end

% Cerchio di consegna
th = linspace(0, 2*pi, 40); R = 0.16;
patch(objects.goal(1)+R*cos(th), objects.goal(2)+R*sin(th), 0.004*ones(1,40), ...
    [1 0.9 0.25], 'FaceAlpha',0.7, 'EdgeColor',[0.7 0.6 0], 'LineWidth',1.5);

h.done = true;

end

% ----------------------------------------------------------------------
function V = boxVerts(c, hs)
%calcola gli 8 vertici e 6 facce di parallelepipedo, dati centro e mezze
%misure
c = c(:); hs = hs(:);
local = [ -hs(1) -hs(2) -hs(3);  hs(1) -hs(2) -hs(3);
           hs(1)  hs(2) -hs(3); -hs(1)  hs(2) -hs(3);
          -hs(1) -hs(2)  hs(3);  hs(1) -hs(2)  hs(3);
           hs(1)  hs(2)  hs(3); -hs(1)  hs(2)  hs(3) ]';
V.verts = (local + c)';
V.faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
end
