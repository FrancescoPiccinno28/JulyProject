function plotPolicyField(grid, Q, goalXY, startsXY, titleStr)
% Visualizza la politica appresa dal Reinforcement Learning (task7)
% heatmap e direzione ottima per ogni cella 
%
% INPUT:
%   grid - griglia 
%   Q  - tabella dei valori [nStati x 8]
%   goalXY  - meta
%   startsXY - [2 x N] partenze dimostrative (world), opzionale
%   titleStr - titolo, opzionale

if nargin < 4, startsXY = []; end
if nargin < 5, titleStr = 'Politica appresa (RL)'; end

[ny, nx] = size(grid.occ);
% offset riga/colonna per le 8 azioni possibili
dR = [-1 -1 -1  0 0  1 1 1];
dC = [-1  0  1 -1 1 -1 0 1];

% conversione coord. griglia --> indice lineare
sIdx = @(r,c) (c-1)*ny + r;

% Funzione valore V(cella) = max_a Q e direzione azione greedy
V = nan(ny, nx);
U = zeros(ny, nx); Wv = zeros(ny, nx);   % componenti freccia (x,y)
for r = 1:ny
    for c = 1:nx
        if grid.occ(r,c), continue; end
        [v, a] = max(Q(sIdx(r,c), :));
        V(r,c) = v;
        U(r,c) = dC(a); Wv(r,c) = dR(a);
    end
end

figure('Name', titleStr, 'Color','w', 'Position',[80 80 720 680]);
% heatmap della funzione valore
imagesc(grid.xs, grid.ys, V); set(gca,'YDir','normal'); hold on;
colormap(parula); cb = colorbar; cb.Label.String = 'valore  V(s) = max_a Q(s,a)';
axis equal; axis([grid.xs(1) grid.xs(end) grid.ys(1) grid.ys(end)]);
xlabel('X [m]'); ylabel('Y [m]'); title(titleStr);

% ostacoli in grigio scuro
occImg = double(grid.occ); occImg(occImg==0)=nan;
h = imagesc(grid.xs, grid.ys, occImg); set(h,'AlphaData',~isnan(occImg));
colormap(gca, parula);
% ridisegna gli ostacoli come quadrati scuri
[or,oc] = find(grid.occ);
res = grid.res;
for k=1:numel(or)
    x=grid.xs(oc(k)); y=grid.ys(or(k));
    rectangle('Position',[x-res/2 y-res/2 res res], 'FaceColor',[0.25 0.25 0.28], ...
        'EdgeColor','none');
end

% frecce della politica (sottocampionate per leggibilita')
step = max(1, round(min(nx,ny)/22));
[Cc, Rr] = meshgrid(1:step:nx, 1:step:ny);
Xq = grid.xs(Cc); Yq = grid.ys(Rr);
Uq = zeros(size(Rr)); Vq = zeros(size(Rr));
for i=1:numel(Rr)
    if ~grid.occ(Rr(i),Cc(i))
        Uq(i)=U(Rr(i),Cc(i)); Vq(i)=Wv(Rr(i),Cc(i));
    end
end
%campo vettoriale della politica ottima
quiver(Xq, Yq, Uq, Vq, 0.5, 'Color',[0.1 0.1 0.1], 'LineWidth',1);

% meta e partenze
plot(goalXY(1), goalXY(2), 'p', 'MarkerSize',18, 'MarkerFaceColor',[1 0.9 0.2], ...
    'MarkerEdgeColor','k');
if ~isempty(startsXY)
    plot(startsXY(1,:), startsXY(2,:), 'o', 'MarkerSize',10, ...
        'MarkerFaceColor',[0.85 0.1 0.1], 'MarkerEdgeColor','k');
end

end
