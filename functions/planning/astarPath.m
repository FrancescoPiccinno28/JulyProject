function [path, found] = astarPath(grid, startXY, goalXY)
%Pianificazione di percorso con algoritmo A* su griglia 2D.
%

% esplora le celle libere minimizzando  f = g + h  con:
%   g = costo dal nodo iniziale (somma delle distanze tra celle)
%   h = euristica (distanza euclidea al goal, ammissibile)
%
% INPUT:
%   grid    - griglia (occupancyGrid.m)
%   startXY - [x y] partenza (world)
%   goalXY  - [x y] arrivo (world)
%
% OUTPUT:
%   path  - [N x 2] waypoint (world) dal via all'arrivo
%   found - true se e' stato trovato un percorso


[ny, nx] = size(grid.occ);

s = xy2cell(grid, startXY);
g = xy2cell(grid, goalXY);
s = nearestFree(grid, s);
g = nearestFree(grid, g);

N = ny*nx;
gScore = inf(N,1);
fScore = inf(N,1);
cameFrom = zeros(N,1);
closed = false(N,1);
inOpen = false(N,1);

sIdx = sub2ind([ny nx], s(1), s(2));
gIdx = sub2ind([ny nx], g(1), g(2));

gScore(sIdx) = 0;
fScore(sIdx) = heuristic(grid, s, g);
inOpen(sIdx) = true;

% 8 vicini
dR = [-1 -1 -1  0 0  1 1 1];
dC = [-1  0  1 -1 1 -1 0 1];

found = false;
while any(inOpen)
    % nodo aperto con f minimo
    ftmp = fScore; ftmp(~inOpen) = inf;
    [~, cur] = min(ftmp);
    if cur == gIdx
        found = true; break;
    end
    inOpen(cur) = false;
    closed(cur) = true;
    [cr, cc] = ind2sub([ny nx], cur);

    for m = 1:8
        r = cr + dR(m); c = cc + dC(m);
        if r < 1 || r > ny || c < 1 || c > nx, continue; end
        if grid.occ(r,c), continue; end
        nIdx = sub2ind([ny nx], r, c);
        if closed(nIdx), continue; end
        stepCost = grid.res * hypot(dR(m), dC(m));
        tentative = gScore(cur) + stepCost;
        if tentative < gScore(nIdx)
            cameFrom(nIdx) = cur;
            gScore(nIdx) = tentative;
            fScore(nIdx) = tentative + heuristic(grid, [r c], g);
            inOpen(nIdx) = true;
        end
    end
end

if ~found
    path = [];
    return;
end

% Ricostruzione del percorso (dal goal all'inizio)
cellseq = gIdx;
while cameFrom(cellseq(1)) ~= 0
    cellseq = [cameFrom(cellseq(1)); cellseq]; %#ok<AGROW>
end

M = numel(cellseq);
path = zeros(M, 2);
for i = 1:M
    [r, c] = ind2sub([ny nx], cellseq(i));
    path(i,:) = [grid.xs(c), grid.ys(r)];
end

end

% ----------------------------------------------------------------------
function h = heuristic(grid, a, b)
h = grid.res * hypot(a(1)-b(1), a(2)-b(2));
end

% ----------------------------------------------------------------------
function rc = xy2cell(grid, xy)
[~, c] = min(abs(grid.xs - xy(1)));
[~, r] = min(abs(grid.ys - xy(2)));
rc = [r, c];
end

% ----------------------------------------------------------------------
function rc = nearestFree(grid, rc)
% Se la cella e' occupata, cerca la libera piu' vicina
[ny, nx] = size(grid.occ);
if ~grid.occ(rc(1), rc(2)), return; end
for rad = 1:max(ny,nx)
    for dr = -rad:rad
        for dc = -rad:rad
            r = rc(1)+dr; c = rc(2)+dc;
            if r<1||r>ny||c<1||c>nx, continue; end
            if ~grid.occ(r,c)
                rc = [r c]; return;
            end
        end
    end
end
end
