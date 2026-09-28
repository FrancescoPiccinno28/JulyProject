function P2 = simplifyPath(grid, P)
% Semplifica un percorso A* "line-of-sight shortcutting": da un waypoint
% si salta al piu' lontano ancora raggiungibile in linea retta senza
% attraversare celle occupate. Si evitano comunque gli ostacoli, ma con linee più pulite
%


N = size(P,1);
if N <= 2
    P2 = P; return;
end

P2 = P(1,:);
i = 1;
while i < N
    j = N;
    while j > i+1
        if lineClear(grid, P(i,:), P(j,:))
            break;
        end
        j = j - 1;
    end
    P2 = [P2; P(j,:)]; %#ok<AGROW>
    i = j;
end

end

% ----------------------------------------------------------------------
function ok = lineClear(grid, a, b)
% Verifica che il segmento a-b sia clear, campionandolo

d = hypot(b(1)-a(1), b(2)-a(2));
%num totale campioni
nS = max(2, ceil(d / (grid.res/2)));
ok = true;
for t = linspace(0, 1, nS)
% p sono i punti continui
    p = a + t*(b - a);
% trova la cella della griglia più vicina a quel punto continuo
    [~, c] = min(abs(grid.xs - p(1)));
    [~, r] = min(abs(grid.ys - p(2)));
%verifica la collisione
    if grid.occ(r, c)
        ok = false; return;
    end
end
end
