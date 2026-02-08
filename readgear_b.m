clc;


fv = stlread('gear.stl'); % Read stl data
points=round(fv.Points,3); % 3桁に丸める
points=unique(points,'rows');% 重複を削除
plot3(points(:,1),points(:,2),points(:,3),'ob');
index=find(points(:,3)>20);%index of the z value larger than 20
points=points(index,:);
points=[points;0 0 min(points(:,3))];

[theta,rho]=cart2pol(points(:,1),points(:,2)); %円筒座標系に投影する

Theta=linspace(-pi/2,pi/2,round((max(theta)-min(theta))/gear.meshresotheta));
Rho=linspace(min(rho),max(rho),round((max(rho)-min(rho))/gear.meshresorho));

[Theta,Rho]=meshgrid(Theta,Rho);

Z=griddata(theta,rho,points(:,3),Theta,Rho);

Z=Z-max(max(Z));

[X,Y]=pol2cart(Theta,Rho);
% mesh(X,Y,Z,'LineWidth',1.5);
% 
surf(X,Y,Z);
xlabel('x');ylabel('y');zlabel('z');
view([90 50]);
axis equal;
shading interp