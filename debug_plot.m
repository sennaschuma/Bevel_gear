figure(1);
hold on;
surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','b');
contour3(gear.X,gear.Y,gear.Z,20,'Color','k');
xlabel('x');ylabel('y');zlabel('z');
axis equal;shading interp;