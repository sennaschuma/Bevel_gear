R     = 1e-3 ;        % your cutter radius [m]
delta = 5e-6;        % 5 µm run-out
phi   = linspace(0,2*pi,400);

x_outer = (R+delta)*cos(phi);
y_outer = (R+delta)*sin(phi);

x_inner = abs(R-delta)*cos(phi);
y_inner = abs(R-delta)*sin(phi);

figure;
plot(x_outer*1e6, y_outer*1e6, 'r', ...
     x_inner*1e6, y_inner*1e6, 'b','LineWidth',1.2);
axis equal; grid on
xlabel('X [µm]'), ylabel('Y [µm]')
legend('outer envelope','inner envelope')
title('Envelope of a circle (run-out \delta=5µm) around its nominal center')
