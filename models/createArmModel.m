function arm = createArmModel()
% Definisce il modello cinematico (DH)e dinamico del braccio 3 DOF
%
% - q1: rotazione alla base (yaw)
% - q2: spalla (pitch)
% - q3: gomito (pitch)
%


arm.name = 'Arm3DOF';
arm.n = 3;

% --- Lunghezze dei link [m] ---
arm.L0 = 0.10;   % colonna verticale base->spalla
arm.L1 = 0.30;   % lunghezza "braccio" (upper arm, spalla->gomito)
arm.L2 = 0.25;   % lunghezza "avambraccio" (gomito->ee)

% Tabella DH: [a, alpha, d, theta_offset]
arm.DH = [ 0,       pi/2,   arm.L0,  0;
           arm.L1,   0,     0,       0;
           arm.L2,   0,     0,       0];

% --- Parametri dinamici (per la din. Lagrangiana) ---
% Massa concentrata al centro di ciascun link (punto medio del link)
arm.m = [1.5, 1.2, 0.8];       % massa dei link 
arm.r = [0.03, 0.03, 0.025];   % raggio equivalente del link

% Lunghezza "fisica" di ciascun link;
% usata sia per  calcolo del centro di massa che per inerzia
arm.link_length = [arm.L0, arm.L1, arm.L2];

% Offset del baricentro nel frame del link (dall'origine distale del frame
% i al COM): meta' link lungo l'asse di sviluppo. Link 1 = colonna lungo y1
% (non x1); link 2,3 = aste lungo x.
arm.com = { [0; -arm.L0/2; 0], [-arm.L1/2; 0; 0], [-arm.L2/2; 0; 0] };

arm.I = cell(1,3);
%approssimo link come cilindri/aste sottili col baricentro a metà lunghezza
for i = 1:3
    l = arm.link_length(i);
    m_i = arm.m(i);
    It = (1/12)*m_i*l^2;      % assi trasversali
    Il = 0.5*m_i*arm.r(i)^2;  % asse longitudinale
    if i == 1
        arm.I{i} = diag([It, Il, It]);   % colonna lungo y1
    else
        arm.I{i} = diag([Il, It, It]);   % braccio/avambraccio lungo x
    end
end

arm.g = 9.81; % acc. di gravità

% Limiti di giunto [rad] 
arm.qlim = [-pi,    pi;
            -pi/2,  pi/2;
            -pi,    pi];

end
