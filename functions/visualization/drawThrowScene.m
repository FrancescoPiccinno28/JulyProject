function h = drawThrowScene(objects, ballPos, arc, h)
% Disegna la scena del Task 6

if nargin < 4, h = []; end
if nargin < 3, arc = []; end
ballPos = ballPos(:);

if isempty(h)
    hold on;

    % Pavimento
    xl = objects.plot.xlim; yl = objects.plot.ylim;
    patch('XData',[xl(1) xl(2) xl(2) xl(1)],'YData',[yl(1) yl(1) yl(2) yl(2)], ...
        'ZData',[0 0 0 0],'FaceColor',[0.92 0.92 0.92],'FaceAlpha',0.4, ...
        'EdgeColor',[0.7 0.7 0.7]);

    % Cestino: cilindro (parete) + bordo + fondo
    cx = objects.basket.center(1); cy = objects.basket.center(2);
    R  = objects.basket.radius;   rimZ = objects.basket.rimZ;
    botZ = max(0, rimZ - objects.basket.depth);
    th = linspace(0, 2*pi, 40);
    xc = cx + R*cos(th); yc = cy + R*sin(th);
    % parete laterale 
    Xs = [xc; xc]; Ys = [yc; yc]; Zs = [botZ*ones(1,numel(th)); rimZ*ones(1,numel(th))];
    surf(Xs, Ys, Zs, 'FaceColor', objects.basket.color, 'FaceAlpha', 0.35, ...
        'EdgeColor', 'none');
    % bordo
    plot3(xc, yc, rimZ*ones(1,numel(th)), '-', 'Color', objects.basket.color, ...
        'LineWidth', 3);
    % fondo
    patch(xc, yc, botZ*ones(1,numel(th)), objects.basket.color, ...
        'FaceAlpha', 0.5, 'EdgeColor', 'none');

    % Arco di lancio previsto (tratteggiato)
    if ~isempty(arc)
        plot3(arc(1,:), arc(2,:), arc(3,:), '--', 'Color', [0.4 0.4 0.4], ...
            'LineWidth', 1.2);
    end

    % Pallina
    h.ball = plot3(ballPos(1), ballPos(2), ballPos(3), 'o', ...
        'MarkerSize', 11, 'MarkerFaceColor', objects.ball.color, ...
        'MarkerEdgeColor', 'k');
else
    set(h.ball, 'XData', ballPos(1), 'YData', ballPos(2), 'ZData', ballPos(3));
end

end
