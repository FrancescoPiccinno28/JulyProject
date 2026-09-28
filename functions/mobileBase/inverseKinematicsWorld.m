function [q, info] = inverseKinematicsWorld(robot, qb, p_des_world, q0, opts)
% Cinematica inversa del braccio per raggiungere
% un punto espresso nel frame GLOBALE, data una posa fissa della base.
%
% Trasformo il target da world->braccio perchè la IK funziona in quel frame
if nargin < 5, opts = struct(); end

T_wb = baseTransform(robot.base, qb);

% Inversa della trasformazione omogenea world->base:
% (T)^{-1} = [R' , -R'*p ; 0 0 0 1]
R = T_wb(1:3, 1:3);
p = T_wb(1:3, 4);
T_bw = [R', -R'*p; 0 0 0 1];

                                            
% target in coordinate locali del braccio
p_des_world = p_des_world(:);
p_des_base_h = T_bw * [p_des_world; 1];
p_des_base = p_des_base_h(1:3);

%IK locale
[q, info] = inverseKinematics(robot.arm, p_des_base, q0, opts);

end
