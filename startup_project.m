function startup_project()
%STARTUP_PROJECT Aggiunge al path MATLAB tutte le cartelle del
% progetto JulyProject, cosi' che modelli, funzioni e task siano
% richiamabili da qualunque punto.
%
% Uso: eseguire una volta all'apertura del progetto:
%   >> startup_project
%
% La funzione ricava la propria posizione su disco, quindi funziona
% indipendentemente dalla cartella corrente.

thisFile = mfilename('fullpath');
root = fileparts(thisFile);

addpath(fullfile(root, 'models'));
addpath(fullfile(root, 'functions', 'kinematics'));
addpath(fullfile(root, 'functions', 'dynamics'));
addpath(fullfile(root, 'functions', 'mobileBase'));
addpath(fullfile(root, 'functions', 'trajectory'));
addpath(fullfile(root, 'functions', 'visualization'));
addpath(fullfile(root, 'functions', 'planning'));
addpath(fullfile(root, 'functions', 'projectile'));
addpath(fullfile(root, 'tasks'));

fprintf('[JulyProject] Path configurato. Cartelle aggiunte:\n');
fprintf('  - models\n');
fprintf('  - functions/{kinematics, dynamics, mobileBase, trajectory, visualization, planning, projectile}\n');
fprintf('  - tasks\n');
fprintf(['Esegui uno dei seguenti task:\ntask1_pickPlace\ntask1_pickPlaceTorque\ntask2_pickPlaceRamp\n' ...
    'task3_pickPlaceObstacles\ntask3b_pickPlaceObstaclesRL\ntask4_catchBall\ntask4b_catchBallRL\n' ...
    'task4c_catchBallRL_Joint\n' ...
    'task5_forcePush\ntask6_throwBall\ntask7navRL' ...
    '\ntask7_navRL\n']);

end
