function robot = createRobotModel()
% Assembla il modello completo del robot mobile
% manipolatore
%
%   arm  = robot.arm;    % modello braccio  (createArmModel.m)
%   base = robot.base;   % modello base     (createBaseModel.m)

robot.name = 'MobileManipulator3DOF';
robot.arm  = createArmModel();
robot.base = createBaseModel();

% Configurazione completa iniziale:
%   base : [x; y; theta]
%   arm  : [q1; q2; q3]
robot.q0.base = robot.base.q0;
robot.q0.arm  = [0; pi/4; -pi/2];

end
