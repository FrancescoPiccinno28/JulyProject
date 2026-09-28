function [Fs, Fk] = frictionForces(block)
%Soglie di forza d'attrito per un blocco su un piano
% orizzontale 

%   Fs = mu_s * m * g   attrito statico 
%   Fk = mu_k * m * g   attrito dinamico


N = block.mass * block.g;     % reazione normale del piano
Fs = block.mu_s * N;
Fk = block.mu_k * N;

end
