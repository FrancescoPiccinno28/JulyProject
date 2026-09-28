function [R, p] = basePoseToRT(qb)
% Converte la configurazione della base mobile (qb) nella matrice di
% rotazione R (3x3) e nel vettore posizione p (3x1) del punto di contatto
% con il terreno rispetto al frame globale.
%
% La funzione gestisce due casi a seconda del task:
% 1) Caso planare (Task 1): qb = [x; y; theta]
%    Il moto avviene solo sul piano xy con imbardata attorno a z.
% 2) Caso 3D per terreno con dislivello (Task 2): qb = [x; y; z; roll; pitch; yaw]
%    La terna di orientamento è calcolata tramite angoli di Eulero ZYX
%    (R = Rz(yaw) * Ry(pitch) * Rx(roll)). Il pitch permette di gestire
%    l'inclinazione della base durante la salita sulla rampa.

% Assicuro il formato vettore colonna
qb = qb(:);

switch numel(qb)
    case 3
        % Task 1: moto nel piano
        x = qb(1);
        y = qb(2);
        yaw = qb(3);
        
        R = rotz(yaw);
        p = [x; y; 0];
        
    case 6
        % Task 2: base orientata nello spazio 3D
        x = qb(1);
        y = qb(2);
        z = qb(3);
        roll  = qb(4);
        pitch = qb(5);
        yaw   = qb(6);
        
        % Sequenza di rotazioni intrinseche Z-Y-X (yaw-pitch-roll)
        R = rotz(yaw) * roty(pitch) * rotx(roll);
        p = [x; y; z];
        
    otherwise
        error('Dimensione non valida per qb: attesi 3 o 6 elementi, trovati %d.', numel(qb));
end

end

%% Matrici di rotazione elementari attorno agli assi principali

function R = rotx(a)
    c = cos(a);
    s = sin(a);
    R = [1  0  0;
         0  c -s;
         0  s  c];
end

function R = roty(a)
    c = cos(a);
    s = sin(a);
    R = [ c 0 s;
          0 1 0;
         -s 0 c];
end

function R = rotz(a)
    c = cos(a);
    s = sin(a);
    R = [c -s 0;
         s  c 0;
         0  0 1];
end
