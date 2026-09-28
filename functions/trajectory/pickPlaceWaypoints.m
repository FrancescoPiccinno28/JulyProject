function waypoints = pickPlaceWaypoints(objects)
% Genera i punti cartesiani (world frame) che
% definiscono il task di pick & place dell'end-effector.
%
% sequenza:
%   1) HOME       - posa di partenza
%   2) PICK_APP   - sopra al pezzo (approccio)
%   3) PICK       - sul pezzo (chiusura pinza)
%   4) PICK_RET   - risalita col pezzo
%   5) PLACE_APP  - sopra al target
%   6) PLACE      - deposito (apertura pinza)
%   7) PLACE_RET  - risalita finale

% OUTPUT:
%   waypoints - struct array con campi:
%       .name - etichetta del waypoint
%       .pos  - posizione EE [3x1] nel world frame
%       .gripper - stato pinza (open/close)
%       .holding - true se il pezzo e' afferrato in quel tratto

pick  = objects.pickPose(:);
place = objects.placePose(:);
h     = objects.approachHeight;

% Posa di HOME: sopra al pezzo da prelevare
home = pick + [0; 0; h];

wp = struct('name', {}, 'pos', {}, 'gripper', {}, 'holding', {});

wp(end+1) = mk('HOME',       home,                         'open',  false);
wp(end+1) = mk('PICK_APP',   pick + [0;0;h],               'open',  false);
wp(end+1) = mk('PICK',       pick,                         'close', false);
wp(end+1) = mk('PICK_RET',   pick + [0;0;h],               'close', true);
wp(end+1) = mk('PLACE_APP',  place + [0;0;h],              'close', true);
wp(end+1) = mk('PLACE',      place,                        'open',  true);
wp(end+1) = mk('PLACE_RET',  place + [0;0;h],              'open',  false);

waypoints = wp;

end

% ----------------------------------------------------------------------
function s = mk(name, pos, gripper, holding)
% Helper per creare struct per ogni waypoint
s.name = name;
s.pos = pos(:);
s.gripper = gripper;
s.holding = holding;
end
