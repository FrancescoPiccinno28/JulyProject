function setupFigureRamp(objects)
% Prepara la figura 3D per il Task 2 
axis equal;
grid on;
hold on;
xlabel('X [m]');
ylabel('Y [m]');
zlabel('Z [m]');
title('Task 2 - Pick & Place con dislivello (rampa)');

xlim(objects.plot.xlim);
ylim(objects.plot.ylim);
zlim(objects.plot.zlim);

view(-40, 18); 
camlight('headlight');
lighting gouraud;

end
