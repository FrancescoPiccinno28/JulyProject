function [Q, snaps, curve, hist] = qLearnGrid(grid, startXY, goalXY, opts)
% Pianificazione del percorso della base tramite Q-LEARNING
%
% checkpoint per mostrare l'evoluzione'
%
%   - stati: celle della griglia
%   - azioni: 8 mosse (orto/diagonali);
%   - ricompensa: +100 all'arrivo, -1 per passo, -3 se resta fermo);
%

[ny, nx] = size(grid.occ);
nA = 8;
%Vettori di spostamento
dR = [-1 -1 -1  0 0  1 1 1];
dC = [-1  0  1 -1 1 -1 0 1];

sIdx = @(r,c) (c-1)*ny + r;                 % mappatura indice lineare cella
%conversione coordinate a indici griglia
sc = xy2cell(grid, startXY);  sc = nearestFree(grid, sc);
gc = xy2cell(grid, goalXY);   gc = nearestFree(grid, gc);

startS = sIdx(sc(1), sc(2));
goalS  = sIdx(gc(1), gc(2));

% penalita' collisione braccio (opzionale): maschera (r,c,azione)
armBlocked = []; armPen = -3;
if isfield(opts,'armBlocked'), armBlocked = opts.armBlocked; end
if isfield(opts,'armPen'),     armPen     = opts.armPen;     end

%Inizializzazione [stati x azioni]
Q = zeros(ny*nx, nA);

% ---- Reward shaping basato su potenziale(distanza euclidea alla meta') ----
%Accellera l'apprendimento preservando la politica ottima
Phi = @(r,c) -opts.shapeC * hypot(r-gc(1), c-gc(2));

                                           
% setup checkpoint
ckset = false(1, opts.episodes+1);
ckset(opts.checkpoints(opts.checkpoints<=opts.episodes)) = true;

snaps = struct('episode',{},'path',{},'success',{},'len',{},'reach',{});
curve = [];
                                           
% Metriche per la curva di apprendimento
hist.reward  = zeros(1, opts.episodes);
hist.steps   = zeros(1, opts.episodes);
hist.success = zeros(1, opts.episodes);
hist.eps     = zeros(1, opts.episodes);
                                           
% centro cella di arrivo (world)
goalW = [grid.xs(gc(2)), grid.ys(gc(1))];

for ep = 1:opts.episodes
    % Decadimento del tasso di esplorazione epsilon
    eps = max(opts.epsMin, opts.epsMax*(1 - ep/opts.epsDecayEp));
                                           
    %selezione punto di partenza (fisso/random)
    if isfield(opts,'randomStart') && opts.randomStart
        while true
            rr = randi(ny); cc = randi(nx);
            if ~grid.occ(rr,cc) && sIdx(rr,cc) ~= goalS, break; end  % meta esclusa dagli start
        end
        r = rr; c = cc; s = sIdx(r,c);
    else
        r = sc(1); c = sc(2); s = startS;
    end
    epReward = 0; reachedGoal = false; nSteps = 0;
    for step = 1:opts.maxSteps
        nSteps = step;
        %politica epsilon-greedy
        if rand < eps
            a = randi(nA);
        else
            [~, a] = max(Q(s,:));
        end
        nr = r + dR(a); nc = c + dC(a);
        % collisione base (bordi/muri) oppure braccio nell'ostacolo
        blocked = nr<1 || nr>ny || nc<1 || nc>nx || grid.occ(nr,nc);
        armBlk = ~blocked && ~isempty(armBlocked) && ...
                 sIdx(nr,nc)~=goalS && armBlocked(nr,nc,a);
        if blocked || armBlk
            if armBlk, rBase = armPen; else, rBase = -3; end
            ns = s; nr = r; nc = c;
        else
            ns = sIdx(nr,nc);
            if ns == goalS, rBase = 100; else, rBase = -1; end
        end
        % shaping: F(s,s') = gamma*Phi(s') - Phi(s) (solo se ci si muove)
        rew = rBase;
        if opts.shape && ~blocked && ~armBlk
            rew = rew + opts.gamma*Phi(nr,nc) - Phi(r,c);
        end

        % TD(0): la meta e' terminale (nessun bootstrap)
        if ns == goalS
            Q(s,a) = Q(s,a) + opts.alpha*(rew - Q(s,a));
        else
            Q(s,a) = Q(s,a) + opts.alpha*(rew + opts.gamma*max(Q(ns,:)) - Q(s,a));
        end

        % Registro il reward reale non alterato dallo shaping
        epReward = epReward + rBase;        % ricompensa VERA (senza shaping)
        r = nr; c = nc; s = ns;
        if s == goalS, reachedGoal = true; break; end
    end
    hist.reward(ep)  = epReward;
    hist.steps(ep)   = nSteps;
    hist.success(ep) = reachedGoal;
    hist.eps(ep)     = eps;

    % Valutazione con rollout deterministico ai checkpoint
    if ckset(ep)
        [p,su,ln] = rollout(Q, grid, sc, gc);
        rch = min(hypot(p(:,1)-goalW(1), p(:,2)-goalW(2)));
        snaps(end+1) = struct('episode',ep,'path',p,'success',su,'len',ln,'reach',rch); %#ok<AGROW>
    end
    if mod(ep, opts.logEvery)==0 || ep==1
        [~,su,ln] = rollout(Q, grid, sc, gc);
        curve(end+1,:) = [ep, su, ln]; %#ok<AGROW>
    end
end

% snapshot finale
[p,su,ln] = rollout(Q, grid, sc, gc);
rch = min(hypot(p(:,1)-goalW(1), p(:,2)-goalW(2)));
snaps(end+1) = struct('episode',opts.episodes,'path',p,'success',su,'len',ln,'reach',rch);

end

% ======================================================================
function [path, success, len] = rollout(Q, grid, sc, gc)
% Genera la traiettoria seguendo la politica pura (greedy) senza esplorazione.
% Interrompe l'esecuzione in caso di vicoli ciechi o cicli infiniti.

[ny, nx] = size(grid.occ);
dR = [-1 -1 -1  0 0  1 1 1];
dC = [-1  0  1 -1 1 -1 0 1];
sIdx = @(r,c) (c-1)*ny + r;

r = sc(1); c = sc(2);
path = [grid.xs(c), grid.ys(r)];
visits = zeros(ny,nx); visits(r,c)=1;
success = false;
cap = 4*(nx+ny);
for k = 1:cap
    s = sIdx(r,c);
    [~, a] = max(Q(s,:));
    nr = r + dR(a); nc = c + dC(a);
    % Movimento non valido: politica non ancora convergente
    if nr<1 || nr>ny || nc<1 || nc>nx || grid.occ(nr,nc)
        break;                          % politica bloccata -> fallita
    end
    r = nr; c = nc;
    path(end+1,:) = [grid.xs(c), grid.ys(r)]; %#ok<AGROW>
    if r==gc(1) && c==gc(2), success = true; break; end

% Criterio anti-loop (se ripassa 3 volte sulla stessa cella, fallisce)
    visits(r,c) = visits(r,c)+1;
    if visits(r,c) >= 3, break; end     % ciclo -> fallita
end
len = size(path,1)-1;
end

% ======================================================================
function rc = xy2cell(grid, xy)
%Mappa coordinate cartesiane negli indici di riga e colonna della griglia
[~, c] = min(abs(grid.xs - xy(1)));
[~, r] = min(abs(grid.ys - xy(2)));
rc = [r, c];
end

% ======================================================================
function rc = nearestFree(grid, rc)
% se la cella è occupata, cerca la cella più vicina
[ny, nx] = size(grid.occ);
if ~grid.occ(rc(1), rc(2)), return; end
for rad = 1:max(ny,nx)
    for dr = -rad:rad
        for dc = -rad:rad
            r = rc(1)+dr; c = rc(2)+dc;
            if r<1||r>ny||c<1||c>nx, continue; end
            if ~grid.occ(r,c), rc = [r c]; return; end
        end
    end
end
end
