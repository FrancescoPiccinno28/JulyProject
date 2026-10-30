function [Q, QD, TAU, info] = simulateArmControl(armPlant, armCtrl, law, Qref, QDref, QDDref, dt, gains)
% Simulazione dinamica con IMPIANTO e CONTROLLORE separati.
%   armPlant : modello che genera il moto (dinamica diretta, integrata RK4)
%   armCtrl  : modello usato dal controllore (puo' differire dall'impianto)
%   law='ct' : computed torque  tau = Mc(qdd_ref+Kd e_dot+Kp e)+Cc qd+Gc
%   law='pdg': PD + comp. gravita'  tau = Gc + Kp e + Kd e_dot
% gains: struct con Kp, Kd (scalari o [nx1]).

n = armPlant.n; N = size(Qref,2);
Q=zeros(n,N); QD=zeros(n,N); TAU=zeros(n,N);
q=Qref(:,1); qd=QDref(:,1);
Kp=gains.Kp(:); Kd=gains.Kd(:);

for i=1:N
    e  = Qref(:,i)-q;
    ed = QDref(:,i)-qd;
    switch law
        case 'ct'
            [M,C,G]=computeDynamicsArm(armCtrl,q,qd);
            tau = M*(QDDref(:,i)+Kd.*ed+Kp.*e) + C*qd + G;
        case 'pdg'
            [~,~,G]=computeDynamicsArm(armCtrl,q,qd);
            tau = G + Kp.*e + Kd.*ed;
        otherwise
            error('law deve essere ''ct'' o ''pdg''.');
    end
    Q(:,i)=q; QD(:,i)=qd; TAU(:,i)=tau;
    [q,qd]=rk4(armPlant,q,qd,tau,dt);          % integra l'IMPIANTO
end
info.maxPosErr=max(abs(Qref-Q),[],'all');
info.maxVelErr=max(abs(QDref-QD),[],'all');
end

% ----------------------------------------------------------------------
function [q2,qd2]=rk4(arm,q,qd,tau,dt)
[a1,b1]=f(arm,q,qd,tau);
[a2,b2]=f(arm,q+0.5*dt*a1,qd+0.5*dt*b1,tau);
[a3,b3]=f(arm,q+0.5*dt*a2,qd+0.5*dt*b2,tau);
[a4,b4]=f(arm,q+dt*a3,qd+dt*b3,tau);
q2 =q +(dt/6)*(a1+2*a2+2*a3+a4);
qd2=qd+(dt/6)*(b1+2*b2+2*b3+b4);
end
function [dq,dv]=f(arm,q,qd,tau)
dq=qd; dv=forwardDynamics(arm,q,qd,tau);
end
