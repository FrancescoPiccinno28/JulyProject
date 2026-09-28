function gw = rampGridWorld(objects)
% Costruisce il mondo a griglia (MDP) per l'apprendimento del percorso


res = objects.grid.res;
xs = objects.grid.xlim(1):res:objects.grid.xlim(2);
ys = objects.grid.ylim(1):res:objects.grid.ylim(2);
nx = numel(xs); ny = numel(ys);

valid = true(ny, nx);
bx = objects.barrier.x; by = objects.barrier.y;
for iy = 1:ny
    for ix = 1:nx
        if xs(ix) >= bx(1) && xs(ix) <= bx(2) && ys(iy) >= by(1) && ys(iy) <= by(2)
            valid(iy, ix) = false;
        end
    end
end

[~, sx] = min(abs(xs - objects.grid.start(1)));
[~, sy] = min(abs(ys - objects.grid.start(2)));
[~, gx] = min(abs(xs - objects.grid.goal(1)));
[~, gy] = min(abs(ys - objects.grid.goal(2)));

gw.xs = xs; gw.ys = ys; gw.nx = nx; gw.ny = ny;
gw.valid = valid;
gw.start = [sy, sx];
gw.goal  = [gy, gx];
gw.res = res;

end
