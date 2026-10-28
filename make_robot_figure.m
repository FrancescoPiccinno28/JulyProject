function make_robot_figure()
%MAKE_ROBOT_FIGURE Disegna il robot fermo in una posa d'esempio, etichetta
% i frame (base, spalla, gomito, end-effector) e salva l'immagine in
% report/media/robot_architecture.png (per la Figura 2.1 della relazione).
%
% Uso:  >> make_robot_figure
% Puoi anche ruotare la vista a mano e ri-salvare, oppure cambiare la posa
% 'q' qui sotto.

root = fileparts(mfilename('fullpath'));
run(fullfile(root,'startup_project.m'));

robot = createRobotModel();
qb = [0; 0; 0];            % base ferma all'origine
q  = [0.5; 0.6; -1.0];     % posa del braccio (articolata, link ben distinti)

% Origini dei frame nel world (per le etichette)
[~, Tall] = forwardKinematicsWorld(robot, qb, q);
nF = numel(Tall);
P = zeros(3,nF);
for i = 1:nF, P(:,i) = Tall{i}(1:3,4); end

% Nomi dei frame (base braccio, spalla, gomito, end-effector)
allNames = {'Base','Spalla','Gomito','End-effector'};
names = allNames(1:min(nF,4));

fig = figure('Color','w','Position',[100 100 780 660]);
ax = axes(fig); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
xlabel(ax,'X [m]'); ylabel(ax,'Y [m]'); zlabel(ax,'Z [m]');
view(ax, 135, 18);

% Robot
drawRobot(robot, qb, q);

% Piano di terra (riferimento visivo)
patch(ax, [-0.3 0.6 0.6 -0.3], [-0.35 -0.35 0.35 0.35], [0 0 0 0], ...
    [0.93 0.93 0.93], 'FaceAlpha', 0.4, 'EdgeColor', [0.8 0.8 0.8]);

% Etichette dei frame
for i = 1:numel(names)
    text(P(1,i)+0.02, P(2,i)+0.02, P(3,i)+0.04, names{i}, ...
        'FontWeight','bold','FontSize',11,'Color',[0 0 0.6]);
end

% Limiti con un po' di margine attorno al robot
pad = 0.12;
xlim(ax,[min([P(1,:),-0.1])-pad, max(P(1,:))+pad]);
ylim(ax,[min(P(2,:))-pad,        max(P(2,:))+pad]);
zlim(ax,[0,                      max(P(3,:))+pad]);
title(ax,'Architettura: base mobile + braccio 3-DOF');

% Salvataggio
media = fullfile(root,'report','media');
if ~exist(media,'dir'), mkdir(media); end
outfile = fullfile(media,'robot_architecture.png');
exportgraphics(ax, outfile, 'Resolution', 200);
fprintf('Immagine salvata in: %s\n', outfile);

end
