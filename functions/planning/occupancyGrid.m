function grid = occupancyGrid(objects)

% Costruisce una griglia di occupazione, per la pianificazione del percorso della base
% I muri sono ''gonfiati'' per avere un margine migliori

res = objects.plan.res;
inflate = objects.plan.inflate;

xl = objects.plot.xlim;
yl = objects.plot.ylim;
xs = xl(1):res:xl(2);
ys = yl(1):res:yl(2);
nx = numel(xs); ny = numel(ys);

occ = false(ny, nx);

for k = 1:numel(objects.obstacles)
    ob = objects.obstacles(k);
    % Ostacolo sopraelevato (base ci passa sotto) -> non blocca la base
    if ob.z(1) > objects.baseClear
        continue;
    end
    xmin = ob.x(1) - inflate;  xmax = ob.x(2) + inflate;
    ymin = ob.y(1) - inflate;  ymax = ob.y(2) + inflate;
    for iy = 1:ny
        if ys(iy) < ymin || ys(iy) > ymax, continue; end
        for ix = 1:nx
            if xs(ix) >= xmin && xs(ix) <= xmax
                occ(iy, ix) = true;
            end
        end
    end
end

grid.occ = occ;
grid.xs = xs;
grid.ys = ys;
grid.res = res;

end
