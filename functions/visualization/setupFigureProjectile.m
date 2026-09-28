function setupFigureProjectile(objects)
% Prepara la figura 3D per il Task 4.

clf;
axis equal;
grid on;
hold on;
xlabel('X [m]');
ylabel('Y [m]');
zlabel('Z [m]');
title('Task 4 - Cattura al volo (intercettazione balistica)');

xlim(objects.plot.xlim);
ylim(objects.plot.ylim);
zlim(objects.plot.zlim);

view(-58, 26);   
camlight('headlight');
lighting gouraud;

end
