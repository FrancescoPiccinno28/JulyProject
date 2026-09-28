function h = drawPushScene(objects, blockCenter, Fvec, eePos, h)
% Disegna (o aggiorna) la scena del Task 5: piano di terra,
% blocco mobile e vettore della forza esercitata dall'end-effector.
%
% INPUT:
%   objects     - scena (createPushScene.m)
%   blockCenter - centro corrente del blocco [3x1]
%   Fvec        - vettore forza esercitata all'EE [3x1] [N] (per la freccia)
%   eePos       - posizione dell'end-effector [3x1] (origine della freccia)
%   h      - (opzionale) handle grafici per aggiornamento

if nargin < 5, h = []; end
blockCenter = blockCenter(:);
Fvec = Fvec(:);
eePos = eePos(:);

Vb = boxVerts(blockCenter, objects.block.size/2);

fscale = 0.010;                 % m per N (lunghezza freccia)
Fmag = norm(Fvec);
arrow = Fvec * fscale;

if isempty(h)
    hold on;
    % Pavimento
    xl = objects.plot.xlim; yl = objects.plot.ylim;
    patch('XData',[xl(1) xl(2) xl(2) xl(1)],'YData',[yl(1) yl(1) yl(2) yl(2)], ...
        'ZData',[0 0 0 0],'FaceColor',[0.9 0.9 0.9],'FaceAlpha',0.4, ...
        'EdgeColor',[0.7 0.7 0.7]);

    % Posizione iniziale del blocco (riferimento, tratteggiata a terra)
    plot3(objects.block.center0(1), objects.block.center0(2), 0.002, ...
        'k+', 'MarkerSize', 8, 'LineWidth', 1);

    % Blocco
    h.block = patch('Vertices', Vb.verts, 'Faces', Vb.faces, ...
        'FaceColor', objects.block.color, 'FaceAlpha', 0.95, 'EdgeColor','k');

    % Vettore forza all'EE
    h.arrow = quiver3(eePos(1), eePos(2), eePos(3), arrow(1), arrow(2), arrow(3), ...
        0, 'Color', [0.85 0.1 0.1], 'LineWidth', 3, 'MaxHeadSize', 2);

    % Etichetta numerica della forza
    h.ftext = text(eePos(1), eePos(2), eePos(3)+0.10, ...
        sprintf('F = %.1f N', Fmag), 'Color', [0.85 0.1 0.1], ...
        'FontWeight', 'bold');
else
    set(h.block, 'Vertices', Vb.verts);
    set(h.arrow, 'XData', eePos(1), 'YData', eePos(2), 'ZData', eePos(3), ...
        'UData', arrow(1), 'VData', arrow(2), 'WData', arrow(3));
    set(h.ftext, 'Position', [eePos(1), eePos(2), eePos(3)+0.10], ...
        'String', sprintf('F = %.1f N', Fmag));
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
