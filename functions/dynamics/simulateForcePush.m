function sim = simulateForcePush(p)
% Spinta a FORZA CONTROLLATA con contatto ELASTICO (la forza EMERGE dalla
% simulazione, non e' imposta).
%   contatto:   Fc = Ke * max(0, xee - xface)      (molla, solo compressione)
%   blocco:     m*a = Fc - attrito Coulomb (spunto Fs, dinamico Fk, stiction)
%   controllo:  xee_dot = ki*(Fdes - Fc)           (anello di forza integrale)
% Il controllore NON conosce Ke ne' l'attrito: regola Fc->Fdes agendo
% sulla posizione dell'EE.
%
% Profilo di Fdes a due livelli: F1 (sotto lo spunto -> blocco fermo,
% regolazione pulita) poi F2 (sopra lo spunto -> il blocco si stacca).
%
% p: m, mu_s, mu_k, g, Ke, ki, xface0, dt, F1, F2, Tr, Th1, Th2

dt=p.dt; Fs=p.mu_s*p.m*p.g; Fk=p.mu_k*p.m*p.g;
T = 3*p.Tr + p.Th1 + p.Th2 + 0.5;          % + assestamento finale
t = 0:dt:T; N=numel(t);

Fdes=zeros(1,N);
for k=1:N, Fdes(k)=profile2(t(k),p); end

xee=p.xface0; xface=p.xface0; vb=0; moving=false;
XEE=zeros(1,N); XF=zeros(1,N); FC=zeros(1,N); VB=zeros(1,N);

for k=1:N
    Fc = p.Ke*max(0, xee-xface);           % forza di contatto (molla)
    if ~moving
        if Fc>Fs, moving=true; a=(Fc-Fk)/p.m; else a=0; vb=0; end
    else
        a=(Fc-Fk)/p.m;
    end
    vee = p.ki*(Fdes(k)-Fc);                % controllo di forza
    XEE(k)=xee; XF(k)=xface; FC(k)=Fc; VB(k)=vb;
    vb = vb + a*dt;  if vb<0, vb=0; moving=false; end
    xface = xface + vb*dt;
    xee = xee + vee*dt;
end

sim.t=t; sim.Fdes=Fdes; sim.Fc=FC; sim.xee=XEE; sim.xface=XF; sim.vb=VB;
sim.Fs=Fs; sim.Fk=Fk; sim.blockDisp=XF(end)-p.xface0;
tStatic = p.Tr+p.Th1;                       % fine prima tenuta (sotto spunto)
act = Fdes>0.5;
sim.ferrMax = max(abs(Fdes(act)-FC(act)));                       % include transitorio di spunto
stat = act & (t<=tStatic);
sim.ferrStatRms = sqrt(mean((Fdes(stat)-FC(stat)).^2));          % fase di regolazione pulita
sim.ferrRms = sqrt(mean((Fdes(act)-FC(act)).^2));
end

% ----------------------------------------------------------------------
function F=profile2(t,p)
% 0->F1 (Tr) | F1 (Th1) | F1->F2 (Tr) | F2 (Th2) | F2->0 (Tr) | 0
t1=p.Tr; t2=t1+p.Th1; t3=t2+p.Tr; t4=t3+p.Th2; t5=t4+p.Tr;
if t<t1,      s=t/p.Tr;            F=p.F1*sm(s);
elseif t<t2,                        F=p.F1;
elseif t<t3,  s=(t-t2)/p.Tr;        F=p.F1+(p.F2-p.F1)*sm(s);
elseif t<t4,                        F=p.F2;
elseif t<t5,  s=(t-t4)/p.Tr;        F=p.F2*(1-sm(s));
else,                               F=0;
end
end
function y=sm(s), y=10*s.^3-15*s.^4+6*s.^5; end
