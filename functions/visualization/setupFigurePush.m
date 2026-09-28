function setupFigurePush(objects)
% Prepara la figura 3D per il Task 5

clf;
axis equal;
grid on;
hold on;
xlabel('X [m]');
ylabel('Y [m]');
zlabel('Z [m]');
title('Task 5 - Spinta di un blocco con forza controllata');

xlim(objects.plot.xlim);
ylim(objects.plot.ylim);
zlim(objects.plot.zlim);

view(-25, 14);
camlight('headlight');
lighting gouraud;
camzoom(0.75); 

end
