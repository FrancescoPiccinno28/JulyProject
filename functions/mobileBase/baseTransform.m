function T_wb = baseTransform(base, qb)
% Trasformazione omogenea dal frame world al
% frame della base del braccio, dato lo stato della base mobile.
%
% Lo stato della base puo' essere:
%   - planare  qb = [x; y; theta]                    (task1)
%   - completo qb = [x; y; z; roll; pitch; yaw]      (task2, dislivello)
%
% La trasformazione è data da:
%   T_world^base = [R p; 0 0 0 1] * Trasl(mount_offset)
% dove:
%  R, p (posa del contatto della base)  forniti da basePoseToRT
%   mount_offset alza il frame fino al punto di montaggio
% del braccio, espresso nel frame locale della base (quindi ruota con
% essa quando la base e' inclinata sulla rampa).
%

% OUTPUT:
%   T_wb - matrice omogenea 4x4 world -> base del braccio


[R, p] = basePoseToRT(qb);

T_contact = [R, p; 0 0 0 1];

mo = base.mount_offset;
T_mount = [eye(3), mo; 0 0 0 1];

T_wb = T_contact * T_mount;

end
