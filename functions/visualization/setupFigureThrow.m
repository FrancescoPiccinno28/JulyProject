function setupFigureThrow(objects)
% Prepara la figura 3D per il Task 6 
clf;
axis equal;
grid on;
hold on;
xlabel('X [m]');
ylabel('Y [m]');
zlabel('Z [m]');
title('Task 6 - Lancio della pallina nel cestino');

xlim(objects.plot.xlim);
ylim(objects.plot.ylim);
zlim(objects.plot.zlim);

view(-28, 16);
camlight('headlight');
lighting gouraud;

end
