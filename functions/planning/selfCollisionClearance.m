function d = selfCollisionClearance(robot, q)
%  Distanza minima tra il braccio e il telaio della
% base, per una data configurazione q: per  evitare auto collisioni
%
% Il calcolo dipende solo dalla configurazione del braccio (non dalla
% posa della base): viene svolto nel frame della base. Si considerano i
% segmenti del braccio oltre la colonna di montaggio (braccio superiore
% e avambraccio) e se ne misura la distanza dalla base


base = robot.base;
arm  = robot.arm;

[~, Tall] = forwardKinematics(arm, q);   % frame nel sistema base-braccio
mo = base.mount_offset;                  % offset del montaggio nel frame base

% Punti origine dei frame, riportati nel frame della base
P = zeros(3, numel(Tall));
for i = 1:numel(Tall)
    P(:,i) = Tall{i}(1:3,4) + mo;
end

% AABB del telaio nel frame della base
lo = [-base.length/2; -base.width/2; 0];
hi = [ base.length/2;  base.width/2; base.height];

d = inf;
% Segmenti: frame1->frame2 (braccio superiore), frame2->frame3 (avambraccio).
% Si salta il primo segmento frame0->frame1 (colonna di montaggio, solidale
% alla base).
for seg = 2:numel(Tall)-1
    a = P(:,seg); b = P(:,seg+1);
    for t = 0:0.05:1
        p = a + (b-a)*t;
        dd = norm(max([0;0;0], max(lo - p, p - hi)));
        d = min(d, dd);
    end
end

end
