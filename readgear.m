clc;


fv = stlread('gear.stl'); % Read stl data
points=round(fv.Points,3); % 3桁に丸める
points=unique(points,'rows');% 重複を削除

% index=find(points(:,3)>20);%index of the z value larger than 10
% points=points(index,:);
% 
% points=[points;0 0 min(points(:,3))];
% 
% [theta,rho]=cart2pol(points(:,1),points(:,2)); %円筒座標系に投影する
% rho=rho(~abs(rho-25)<1e-3);
% theta=theta(~abs(rho-25)<1e-3);
% Z=points(:,3);Z=Z(~abs(rho-25)<1e-3);
% A=sortrows([theta rho Z]);
% Theta=linspace(-pi/2,pi/2,round((max(theta)-min(theta))/gear.meshresotheta));
% Rho=linspace(min(rho),max(rho),round((max(rho)-min(rho))/gear.meshresorho));
% 
% [Theta,Rho]=meshgrid(Theta,Rho);
% 
% Z=griddata(A(:,1),A(:,2),A(:,3),Theta,Rho);
% 
% Z=Z-max(max(Z));
% 
% [X,Y]=pol2cart(Theta,Rho);

% % plot3(points(:,1),points(:,2),points(:,3),'ob');
% % index=find(points(:,3)>20);%index of the z value larger than 20
index1=find(points(:,3)>20);%index of the z value larger than 20
index2=find(points(:,3)>10&points(:,3)<25);%index of the z value larger than 10
points1=points(index1,:);points2=points(index2,:);
% points2=[points2; 0,0 min(points2(:,3))];
% plot3(points(:,1),points(:,2),points(:,3),'ob');

% points=[points;0 0 min(points(:,3))];

[theta1,rho1]=cart2pol(points1(:,1),points1(:,2)); %円筒座標系に投影する
Theta1=linspace(-pi/2,pi/2,round((max(theta1)-min(theta1))/gear.meshresotheta));
Rho1=linspace(min(rho1),max(rho1),round((max(rho1)-min(rho1))/gear.meshresorho));


[Theta1,Rho1]=meshgrid(Theta1,Rho1);

Z1=griddata(theta1,rho1,points1(:,3),Theta1,Rho1);

% Z=Z-max(max(Z));

[X1,Y1]=pol2cart(Theta1,Rho1);

[theta2,rho2]=cart2pol(points2(:,1),points2(:,2)); %円筒座標系に投影する
rhon2=rho2(~abs(rho2-25)<1e-3);
Theta2o=linspace(-pi/2,pi/2,round((max(theta2)-min(theta2))/gear.meshresotheta));
Rho2o=linspace(min(rhon2),max(rhon2),round((max(rhon2)-min(rhon2))/gear.meshresorho));

[Theta2,Rho2]=meshgrid(Theta2o,Rho2o);

Z2=griddata(theta2,rho2,points2(:,3),Theta2,Rho2);

% Z=Z-max(max(Z));

[X2,Y2]=pol2cart(Theta2,Rho2);
[m1,n1]=size(X1);[m2,n2]=size(X2);
% match the matrix size
X=[X1;X2 NaN(m2,n1-n2);NaN(m1-m2,n1)];
Y=[Y1;Y2 NaN(m2,n1-n2);NaN(m1-m2,n1)];
Z=[Z1;Z2 NaN(m2,n1-n2);NaN(m1-m2,n1)];

% X=[X1;X2];Y=[Y1;Y2];Z=[Z1;Z2];
Z=Z-max(max(Z));
% X=[reshape(X1,[],1);reshape(X2,[],1)];Y=[reshape(Y1,[],1);reshape(Y2,[],1)];
% Z=[reshape(Z1,[],1);reshape(Z2,[],1)];
% Z=Z-max(max(Z));
% pointsn=unique([X Y Z],'rows');
% 
% % sort by theta
% [tg,rg]=cart2pol(pointsn(:,1),pointsn(:,2));
% A=sortrows([tg,rg,pointsn(:,3)]);


% gear.X=reshape(pointsn(:,1),17,113);
% gear.Y=reshape(pointsn(:,2),17,113);
% gear.Z=reshape(pointsn(:,3),17,113);
% plot3(X1,Y1,Z1,'ob');hold on;plot3(X2,Y2,Z2,'or');hold off
% plot3(pointsn(:,1),pointsn(:,2),pointsn(:,3),'ob');
axis equal;