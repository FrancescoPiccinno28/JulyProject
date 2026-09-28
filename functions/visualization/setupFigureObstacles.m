function setupFigureObstacles(objects)
% Prepara la figura 3D per il Task 3 (piano 
% con ostacoli)
%

clf;
axis equal;
grid on;
hold on;
xlabel('X [m]');
ylabel('Y [m]');
zlabel('Z [m]');
title('Task 3 - Pick & Place con ostacoli (evitamento)');

xlim(objects.plot.xlim);
ylim(objects.plot.ylim);
zlim(objects.plot.zlim);

view(-30, 55);
camlight('headlight');
lighting gouraud;

end
