function [M, C, G] = computeDynamicsArm(arm, q, qd)
% Modello dinamico del braccio 3 DOF,
% formulazione di Eulero-Lagrange, calcolato numericamente.
%  si usa modello del braccio, posizione e vel. giunti per ottenere le tre
%  matrici
% Equazione del moto di un manipolatore:
% 
%
%   M(q) qdd + C(q,qd) qd + G(q) = tau
%
% con:
%   M(q)    - matrice di inerzia
%   C(q,qd) - matrice dei termini di Coriolis/centrifughi (nxn)
%   G(q)    - vettore dei termini gravitazionali (nx1)
%
% METODO:
%   - M(q) e' costruita sommando i contributi cinetici di ciascun link
%     tramite gli Jacobiani del centro di massa:
%
%       M(q) = sum_i [ m_i Jv_i' Jv_i + Jw_i' R_i I_i R_i' Jw_i ]
%
%   - C(q,qd) e' ricavata dai simboli di Christoffel calcolati per
%     differenze finite su M(q):
%
%       c_ijk = 1/2 (dM_ij/dq_k + dM_ik/dq_j - dM_jk/dq_i)
%       C_ij  = sum_k c_ijk * qd_k
%
%   - G(q) deriva dall'energia potenziale gravitazionale, anch'essa
%     per differenze finite:
%
%       G_i = dU/dq_i,   U = sum_i m_i g h_i(q)
%
% INPUT:
%   arm - modello braccio (createArmModel.m)
%   q   - configurazione [3x1]
%   qd  - velocita' di giunto [3x1]
%
% OUTPUT:
%   M, C, G



q  = q(:);
qd = qd(:);
n  = arm.n;


% Matrice di inerzia
M = inertiaMatrix(arm, q);

% Termini di Coriolis/centrifughi via simboli di Christoffel 
C = zeros(n, n);
dM = cell(1, n);
h = 1e-6;
for k = 1:n
    qk = q; qk(k) = qk(k) + h;
    dM{k} = (inertiaMatrix(arm, qk) - M) / h;   % dM/dq_k
end

for i = 1:n
    for j = 1:n
        cij = 0;
        for k = 1:n
            c_ijk = 0.5*( dM{k}(i,j) + dM{j}(i,k) - dM{i}(j,k) );
            cij = cij + c_ijk * qd(k);
        end
        C(i,j) = cij;
    end
end

%  Termini gravitazionali via gradiente dell'energia potenziale 
G = zeros(n, 1);
U0 = potentialEnergy(arm, q);
for i = 1:n
    qi = q; qi(i) = qi(i) + h;
    G(i) = (potentialEnergy(arm, qi) - U0) / h;
end

end

% ======================================================================
function M = inertiaMatrix(arm, q)
%Matrice di inerzia M(q) sommando i contributi dei link.
%calcola energia cinetica di ogni signolo link con lo jacobiano del
%baricentro
n = arm.n;
M = zeros(n, n);

[~, T_all] = forwardKinematics(arm, q);

for i = 1:n
    % Jacobiano lineare(Jv) e angolare(Jw) per link i
    [Jv, Jw, R_i] = comJacobian(arm, q, i, T_all);
    m_i = arm.m(i);
    I_i = arm.I{i};
    M = M + m_i*(Jv'*Jv) + Jw'*(R_i*I_i*R_i')*Jw;
end
% La simmetrizzo per robustezza
M = 0.5*(M + M');
end

% ======================================================================
function [Jv, Jw, R_i] = comJacobian(arm, q, link, T_all)
% Jacobiano del centro di massa del link 'link'.
% Il centro di massa posto a meta' del link, lungo l'asse x del
% frame del link
n = arm.n;
Jv = zeros(3, n);
Jw = zeros(3, n);

% Frame del link 'link' nel frame 0
T_link = T_all{link+1};
R_i = T_link(1:3, 1:3);

% Posizione del centro di massa: meta' lunghezza lungo x locale
Lc = arm.link_length(link)/2;
p_ci = T_link(1:3,4) - R_i*[Lc;0;0];  % il frame link e' all'estremita'
% (l'origine del frame i secondo DH standard e' all'estremita' distale
%  del link i lungo x; il baricentro sta a meta', quindi si arretra)

for j = 1:link
    T_prev = T_all{j};        % frame j-1
    z_prev = T_prev(1:3, 3);
    p_prev = T_prev(1:3, 4);

    Jv(:, j) = cross(z_prev, p_ci - p_prev);
    Jw(:, j) = z_prev;
end
end

% ======================================================================
function U = potentialEnergy(arm, q)
%Energia potenziale gravitazionale del braccio.
% U = sum_i m_i * g * z_ci, con z_ci quota del baricentro del link i.
n = arm.n;
[~, T_all] = forwardKinematics(arm, q);
U = 0;
for i = 1:n
    T_link = T_all{i+1};
    R_i = T_link(1:3,1:3);
    Lc = arm.link_length(i)/2;
    p_ci = T_link(1:3,4) - R_i*[Lc;0;0];
    U = U + arm.m(i)*arm.g*p_ci(3);
end
end
