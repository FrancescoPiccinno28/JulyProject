function h = drawProjectileScene(objects, ballPos, sol, h)
% Disegna (o aggiorna) la scena del Task 4: pavimentoa, punto di lancio, traiettoria PREVISTA della palla, punto di
% cattura e la palla 
%


if nargin < 4, h = []; end
ballPos = ballPos(:);
r = objects.ball.radius;

[sx, sy, sz] = sphere(14);

if isempty(h)
    hold on;

    % pavimento
    xl = objects.plot.xlim; yl = objects.plot.ylim;
    patch('XData',[xl(1) xl(2) xl(2) xl(1)], 'YData',[yl(1) yl(1) yl(2) yl(2)], ...
        'ZData',[0 0 0 0], 'FaceColor',[0.9 0.9 0.9], 'FaceAlpha',0.4, ...
        'EdgeColor',[0.75 0.75 0.75]);

    % Punto di lancio ì
    L = objects.ball.L;
    plot3(L(1), L(2), L(3), '^', 'MarkerSize', 12, ...
        'MarkerFaceColor',[0.3 0.3 0.3], 'MarkerEdgeColor','k');
    text(L(1), L(2), L(3)+0.12, ' lancio', 'FontWeight','bold');

    % Traiettoria prevista 
    if isfield(sol,'arc') && ~isempty(sol.arc)
        plot3(sol.arc(1,:), sol.arc(2,:), sol.arc(3,:), '--', ...
            'Color',[0.85 0.35 0.1], 'LineWidth',1.5);
    end

    % Punto di cattura
    if isfield(sol,'Pcatch')
        Pc = sol.Pcatch;
        plot3(Pc(1),Pc(2),Pc(3), 'x', 'MarkerSize',14, 'LineWidth',2, ...
            'Color',[0 0.5 0]);
        text(Pc(1),Pc(2),Pc(3)+0.10, ' cattura', 'Color',[0 0.5 0], ...
            'FontWeight','bold');
    end

    % Palla 
    h.ball = surf(r*sx + ballPos(1), r*sy + ballPos(2), r*sz + ballPos(3), ...
        'FaceColor', objects.ball.color, 'EdgeColor','none', ...
        'FaceLighting','gouraud');
else
    set(h.ball, 'XData', r*sx + ballPos(1), ...
                'YData', r*sy + ballPos(2), ...
                'ZData', r*sz + ballPos(3));
end

end
