function [T_ee_world, T_all_world, T_wb] = forwardKinematicsWorld(robot, qb, q)
% Cinematica diretta nel frame mondo (trasformazione base + forwardKinematics)

T_wb = baseTransform(robot.base, qb);
[~, T_all] = forwardKinematics(robot.arm, q);

T_all_world = cell(size(T_all));
for i = 1:length(T_all)
    T_all_world{i} = T_wb * T_all{i};
end

T_ee_world = T_all_world{end};

end
