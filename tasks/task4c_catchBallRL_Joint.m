function task4c_catchBallRL_Joint()
% Sia base che braccio imparano con Reinforcement Learning.
% Per la base: uguale a task4b
% Per il braccio: impara, nello spazio dei giunti, la configurazione con cui l'end-effector
% raggiunge la palla. 

% Il robot impara la traiettoria per raggiungere la palla, ma una volta
% imparata la configurazione con cui si raggiunge la palla, si genera con
% profilo quintico la traiettoria (cinematica) per i vari giunti che
% permettono di raggiungere l'obiettivo, per avere una visualizzazione più
% fluida del risultato
%

ensurePath();
fprintf('\n===== TASK 4c: CATTURA CON BASE E BRACCIO APPRESI (RL) =====\n');

robot=createRobotModel(); objects=createProjectileScene();
sol=planInterception(objects, robot);
Pcatch=sol.Pcatch; tCatch=sol.tCatch; tLand=sol.tLand;
vbase=objects.robot.vbase; qHome=robot.q0.arm;
startXY=robot.base.q0(1:2)'; goalXY=sol.baseCatch(1:2)';
fprintf('Palla: volo %.2f s, cattura a t=%.2f s in [%.2f %.2f %.2f]\n', tLand,tCatch,Pcatch);

% ---- BASE: come in task4b ----
res=0.05; grid.xs=-0.30:res:1.10; grid.ys=-0.60:res:0.70; grid.res=res;
grid.occ=false(numel(grid.ys),numel(grid.xs));
bopts.episodes=2000; bopts.alpha=0.5; bopts.gamma=0.95; bopts.epsMax=1; bopts.epsMin=0.05;
bopts.epsDecayEp=1500; bopts.maxSteps=200; bopts.checkpoints=2000; bopts.shape=false; bopts.shapeC=0; bopts.logEvery=100;
rng(1);
fprintf('Addestramento BASE (Q-learning sul piano)...\n');
[~, bsnaps, ~, bhist] = qLearnGrid(grid, startXY, goalXY, bopts);
basePath = bsnaps(end).path;
yawToCatch = atan2(Pcatch(2)-startXY(2), Pcatch(1)-startXY(1));
Wp = pathToBaseWaypoints(basePath, yawToCatch, yawToCatch);
baseFinalPose = Wp(:,end);
fprintf('Base: posa di cattura appresa = [%.2f %.2f]\n', baseFinalPose(1), baseFinalPose(2));

% ---- BRACCIO: RL nello spazio dei giunti verso Pcatch ----
aopts.res=0.22; aopts.q1lim=[-pi/2 pi/2]; aopts.q2lim=[-1.3 1.3]; aopts.q3lim=[-2.3 2.3];
aopts.qHome=qHome; aopts.tol=0.06;
aopts.episodes=8000; aopts.alpha=0.5; aopts.gamma=0.97; aopts.epsMax=1; aopts.epsMin=0.05;
aopts.epsDecayEp=6000; aopts.maxSteps=300; aopts.checkpoints=[5 20 60]; aopts.shapeC=0.0; aopts.logEvery=200;
rng(2);
fprintf('Addestramento BRACCIO (Q-learning nello spazio dei giunti)...\n');
[~, asnaps, ahist] = qLearnJoints(robot, baseFinalPose, Pcatch, aopts);
finalA = asnaps(end);
fprintf('Braccio: config finale q=[%.2f %.2f %.2f], errore EE-palla=%.3f m\n', finalA.q, finalA.eeErr);

% seleziona <=3 iterazioni del braccio non corrette, per mostrare il
% progresso
failed = asnaps(~[asnaps.success]);
if ~isempty(failed)
    e=[failed.eeErr]; [~,ord]=sort(e,'descend'); failed=failed(ord);
    nf=numel(failed); if nf<=3, selI=1:nf; else, selI=unique(round(linspace(1,nf,3))); end
    shownA=failed(selI);
else
    shownA=failed;
end
fprintf('Iterazioni braccio mostrate (errore EE decrescente): ');
for i=1:numel(shownA), fprintf('ep%d(%.2f m) ', shownA(i).episode, shownA(i).eeErr); end
fprintf('| poi la finale (ep %d)\n', finalA.episode);

% ---- ANIMAZIONE ----
dt=0.03; Tend=max(tCatch,tLand)+0.6; tt=0:dt:Tend;
fig=figure('Name','Task 4c - Cattura con base+braccio appresi (RL)','Color','w','Position',[100 100 940 700]);
setupFigureProjectile(objects);
hTitle=title('Task 4c - Base e braccio appresi con RL');
plot3(sol.arc(1,:),sol.arc(2,:),sol.arc(3,:),'--','Color',[0.5 0.5 0.5],'LineWidth',1.2);
plot3(Pcatch(1),Pcatch(2),Pcatch(3),'p','MarkerSize',12,'MarkerFaceColor',[0.9 0.8 0.1],'MarkerEdgeColor','k');
hRobot=drawRobot(robot,[startXY 0]',qHome);
hBall=plot3(sol.arc(1,1),sol.arc(2,1),sol.arc(3,1),'o','MarkerSize',11,'MarkerFaceColor',[0.9 0.35 0.1],'MarkerEdgeColor','k');

nShow=numel(shownA);
for i=1:nShow+1
    if i<=nShow
        s=shownA(i); caught=false;
        autoAdvance(fig,hTitle,sprintf('Prossima iterazione braccio: %d  (%d di %d)', s.episode, i, nShow+1));
        set(hTitle,'String',sprintf('Iterazione %d - il braccio non raggiunge la palla', s.episode));
    else
        s=finalA; caught = s.eeErr<0.08;
        autoAdvance(fig,hTitle,sprintf('Prossima iterazione braccio: FINALE (ep %d)', s.episode));
        set(hTitle,'String',sprintf('Iterazione finale (%d) - configurazione CORRETTA', s.episode));
    end
    [hRobot,hBall]=playAttempt(robot,objects,sol,basePath,yawToCatch,s.q,caught,startXY,qHome,vbase,tt,hRobot,hBall);
    if caught, set(hTitle,'String','PRESA! Palla catturata dal braccio appreso');
    else, set(hTitle,'String',sprintf('Iterazione %d - palla NON catturata', s.episode)); pause(0.4);
        hRobot=drawRobot(robot,[startXY 0]',qHome,hRobot); end
end
fprintf('Task completato.\n');

plotLearningCurve(bhist,'Task 4c - Apprendimento BASE (RL)');
plotLearningCurve(ahist,'Task 4c - Apprendimento BRACCIO (RL nei giunti)');
end

% =====================================================================
function [Q, snaps, hist] = qLearnJoints(robot, basePose, Ptarget, opts)
% Q-learning nello spazio dei giunti: il braccio impara una configurazione
%l cui end-effector raggiunge Ptarget.
% Stati = celle della griglia dei giunti; 
% azioni = +/- su un giunto;
% ricompensa +100 all'arrivo, -1 per passo, con shaping ~ -c*||EE-Ptarget||.
q1v=opts.q1lim(1):opts.res:opts.q1lim(2);
q2v=opts.q2lim(1):opts.res:opts.q2lim(2);
q3v=opts.q3lim(1):opts.res:opts.q3lim(2);
n1=numel(q1v); n2=numel(q2v); n3=numel(q3v); nA=6;
EEd=zeros(n1,n2,n3);
for a=1:n1
  for b=1:n2
    for c=1:n3
      T=forwardKinematicsWorld(robot,basePose,[q1v(a);q2v(b);q3v(c)]);
      EEd(a,b,c)=norm(T(1:3,4)-Ptarget);
    end
  end
end
minD=min(EEd(:)); tol=max(opts.tol, minD+1e-3); goal=EEd<=tol;
[~,sa]=min(abs(q1v-opts.qHome(1))); [~,sb]=min(abs(q2v-opts.qHome(2))); [~,sc]=min(abs(q3v-opts.qHome(3)));
idx=@(a,b,c)(c-1)*n1*n2+(b-1)*n1+a;
dA=[1 0 0;-1 0 0;0 1 0;0 -1 0;0 0 1;0 0 -1];
Q=zeros(n1*n2*n3,nA);
ck=false(1,opts.episodes+1); ck(opts.checkpoints(opts.checkpoints<=opts.episodes))=true;
snaps=struct('episode',{},'q',{},'eeErr',{},'success',{});
hist.reward=zeros(1,opts.episodes); hist.steps=zeros(1,opts.episodes);
hist.success=zeros(1,opts.episodes); hist.eps=zeros(1,opts.episodes);
for ep=1:opts.episodes
  eps=max(opts.epsMin, opts.epsMax*(1-ep/opts.epsDecayEp));
  a=sa; b=sb; c=sc; s=idx(a,b,c); R=0; reached=false; nst=0;
  for step=1:opts.maxSteps
    nst=step;
    if rand<eps, act=randi(nA); else, [~,act]=max(Q(s,:)); end
    na=a+dA(act,1); nb=b+dA(act,2); nc=c+dA(act,3);
    blocked = na<1||na>n1||nb<1||nb>n2||nc<1||nc>n3;
    if blocked, rB=-3; ns=s; na=a; nb=b; nc=c;
    else, ns=idx(na,nb,nc); if goal(na,nb,nc), rB=100; else, rB=-1; end, end
    rew=rB;
    if ~blocked, rew=rew + opts.gamma*(-opts.shapeC*EEd(na,nb,nc)) - (-opts.shapeC*EEd(a,b,c)); end
    Q(s,act)=Q(s,act)+opts.alpha*(rew+opts.gamma*max(Q(ns,:))-Q(s,act));
    R=R+rB; a=na; b=nb; c=nc; s=ns;
    if goal(a,b,c), reached=true; break; end
  end
  hist.reward(ep)=R; hist.steps(ep)=nst; hist.success(ep)=reached; hist.eps(ep)=eps;
  if ck(ep)
    [qq,er,su]=rollJoint(Q,EEd,goal,q1v,q2v,q3v,sa,sb,sc,dA,idx,n1,n2,n3);
    snaps(end+1)=struct('episode',ep,'q',qq,'eeErr',er,'success',su);
  end
end
[qq,er,su]=rollJoint(Q,EEd,goal,q1v,q2v,q3v,sa,sb,sc,dA,idx,n1,n2,n3);
snaps(end+1)=struct('episode',opts.episodes,'q',qq,'eeErr',er,'success',su);
end

% =====================================================================
function [q,er,su]=rollJoint(Q,EEd,goal,q1v,q2v,q3v,sa,sb,sc,dA,idx,n1,n2,n3)
a=sa; b=sb; c=sc; vis=zeros(n1,n2,n3); cap=3*(n1+n2+n3); su=false;
for k=1:cap
  if goal(a,b,c), su=true; break; end
  [~,act]=max(Q(idx(a,b,c),:));
  na=a+dA(act,1); nb=b+dA(act,2); nc=c+dA(act,3);
  if na<1||na>n1||nb<1||nb>n2||nc<1||nc>n3, break; end
  a=na; b=nb; c=nc; vis(a,b,c)=vis(a,b,c)+1; if vis(a,b,c)>=3, break; end
end
q=[q1v(a);q2v(b);q3v(c)]; er=EEd(a,b,c);
end

% =====================================================================
function [hRobot,hBall]=playAttempt(robot,objects,sol,basePath,yawToCatch,qArmTarget,caught,startXY,qHome,vbase,tt,hRobot,hBall)
% Anima un tentativo: la base va  alla posizione di
% cattura entro tCatch; il braccio va da qHome alla configurazione
% appresa qArmTarget. Se 'caught' l'EE incontra la palla a tCatch.
Pcatch=sol.Pcatch; tCatch=sol.tCatch; tLand=sol.tLand;
Wp=pathToBaseWaypoints(basePath, yawToCatch, yawToCatch);
d=sum(sqrt(sum(diff(Wp(1:2,:),1,2).^2,1)));
spd=max(vbase, d/tCatch);
[QBpath,~]=sampleWaypointPath(Wp, tt(2)-tt(1), spd);
nb=size(QBpath,2); QB=zeros(3,numel(tt));
for i=1:numel(tt), k=min(nb,1+round(tt(i)/(tt(2)-tt(1)))); QB(:,i)=QBpath(:,k); end
tc=min(tt,tCatch);
Qarm=quinticTrajectory(qHome,qArmTarget,tCatch,tc);
ball.L=objects.ball.L; ball.v0=objects.ball.v0; ball.g=objects.ball.g;
Pland=ballTrajectory(ball,tLand);
Ball=zeros(3,numel(tt));
for i=1:numel(tt)
  t=tt(i);
  if caught
    if t<=tCatch, Ball(:,i)=ballTrajectory(ball,t);
    else, T=forwardKinematicsWorld(robot,QB(:,i),Qarm(:,i)); Ball(:,i)=T(1:3,4); end
  else
    if t<=tLand, Ball(:,i)=ballTrajectory(ball,t);
    else, Ball(:,i)=[Pland(1);Pland(2);objects.ball.radius]; end
  end
end
for i=1:numel(tt)
  hRobot=drawRobot(robot,QB(:,i),Qarm(:,i),hRobot);
  set(hBall,'XData',Ball(1,i),'YData',Ball(2,i),'ZData',Ball(3,i));
  drawnow; pause((tt(2)-tt(1))*0.3);
end
end

% =====================================================================
function autoAdvance(fig,hTitle,msg)

if ~ishandle(fig)||strcmp(get(fig,'Visible'),'off'), return; end
old=get(hTitle,'String'); set(hTitle,'String',msg,'Color',[0 0 0.7]); drawnow;
pause(2);
if ishandle(fig), set(hTitle,'String',old,'Color','k'); end
end

% =====================================================================
function ensurePath()
if exist('qLearnGrid','file')==2 && exist('planInterception','file')==2 && exist('sampleWaypointPath','file')==2
    return;
end
thisFile=mfilename('fullpath'); root=fileparts(fileparts(thisFile)); run(fullfile(root,'startup_project.m'));
end
