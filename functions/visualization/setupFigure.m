function setupFigure(objects)
% Prepara la figura 3D per l'animazione del task:

%
% I limiti degli assi vengono presi da objects.plot (calcolati in
% createObjects),
%

clf;
axis equal;
grid on;
hold on;
xlabel('X [m]');
ylabel('Y [m]');
zlabel('Z [m]');
title('Task 1 - Pick & Place (Robot mobile 3 DOF)');

xlim(objects.plot.xlim);
ylim(objects.plot.ylim);
zlim(objects.plot.zlim);

view(135, 25);   % vista prospettica
camlight('headlight');
lighting gouraud;

end
