function [X1,Y1,Z1]=extract_vericut_shape(fv)
% function [X2,Y2,Z2]=extract_vericut_shape(fv)
% clc;
% clear;
% fv = stlread('./cutting_3dmodel/vericut20241002.stl'); % Read stl data
% fv = stlread('./cutting_3dmodel/vericut20241029_tomecutter.stl'); % Read stl data
points=round(fv.Points,3); % 3桁に丸める
points=unique(points,'rows');% 重複を削除
figure(1)
plot3(points(:,1),points(:,2),points(:,3),'.b');
axis equal

% close all
[theta,rho]=cart2pol(points(:,1),points(:,2)); %円筒座標系に投影する

% gear.meshresotheta=deg2rad(0.05); %resolution of work, theta axis 
% gear.meshresorho=0.1; % resolution of work, r axis
% Theta=linspace(-pi/4,pi/4,round((max(theta)-min(theta))/gear.meshresotheta));
% Rho=linspace(min(rho),max(rho),round((max(rho)-min(rho))/gear.meshresorho));

% select range
index=find(-pi/10<theta&theta<pi/10);
Theta=theta(index);Rho=rho(index);Z0=points(:,3);Z0=Z0(index);

Z0=Z0-max(max(Z0));
Theta=Theta(Z0>-20);Rho=Rho(Z0>-20);Z0=Z0(Z0>-20);

[X0,Y0]=pol2cart(Theta,Rho);
figure(2)
plot3(X0,Y0,Z0,'.b');axis equal

% 位相合わせ
% M0L = makehgtform('translate',[-0.0,0.0,0],'zrotate',-0.011*pi);
M0L = makehgtform('translate',[-0.0,0.0,0],'zrotate',-6.0/180*pi);% -9.0
mvgear_points=(M0L*[reshape(X0,[],1),reshape(Y0,[],1),reshape(Z0,[],1),...
    ones(size(reshape(Z0,[],1),1),1)]')';
X1=mvgear_points(:,1);Y1=mvgear_points(:,2);Z1=mvgear_points(:,3);
% rotate 45 degree by y-axis
% [X,Y,Z]=mroty(X,Y,Z,-45);
[X,Y,Z]=mroty(X1,Y1,Z1,-0);

% Xr=Xr(~isnan(Xr));
% X=X(~isnan(X));
% Y=Y(~isnan(Y));
% Z=Z(~isnan(Z));

% mesh by cart coordinate
xmax=max(X);xmin=min(X);xrange=xmin:0.05:xmax;
ymax=max(Y);ymin=min(Y);yrange=ymin:0.05:ymax;

[Xr,Yr]=meshgrid(xrange,yrange);

Zr=griddata(X,Y,Z,Xr,Yr);
Zr=Zr-max(max(Zr));

% % mesh by pol coordinate
% [theta,rho]=cart2pol(X,Y);
% % sort by theta
% % ppoints=[theta,rho,Z];
% % ppoints_sorted = unique(round(ppoints,4),'rows');
% % ppoints_sorted = sortrows(ppoints, 2); 
% % theta=ppoints_sorted(:,1);rho=ppoints_sorted(:,2);Z=ppoints_sorted(:,3);
% 
% gear.meshresotheta=deg2rad(0.005); %resolution of work, theta axis 
% gear.meshresorho=0.1; % resolution of work, r axis
% Theta=linspace(min(theta),max(theta),round((max(theta)-min(theta))/gear.meshresotheta));
% Rho=linspace(min(rho),max(rho),round((max(rho)-min(rho))/gear.meshresorho));
% 
% 
% F = scatteredInterpolant(theta, rho, Z, 'linear', 'none');
% [Thetar,Rhor]=meshgrid(Theta,Rho);
% 
% Zr=F(Thetar,Rhor);
% 
% Zr=Zr-max(max(Zr));
% 
% [Xr,Yr]=pol2cart(Thetar,Rhor);
% 
% validMask = ~isnan(Zr);
% Xr = Xr(validMask);
% Yr = Yr(validMask);
% Zr = Zr(validMask);

% shp = alphaShape(X(~isnan(X)), Y(~isnan(Y)), Z(~isnan(Z)));
% inside = inShape(shp, Xr(~isnan(Zr)), Yr(~isnan(Zr)), Zr(~isnan(Zr)));
% Xr = Xr(inside);
% Yr = Yr(inside);
% Zr = Zr(inside);

figure(3)
hold on
plot3(Xr,Yr,Zr,"b.")
% surf(Xr,Yr,Zr);shading interp
axis equal;hold off
mvgear.x=Xr;mvgear.y=Yr;mvgear.z=Zr;
X2=reshape(Xr,[],1);Y2=reshape(Yr,[],1);Z2=reshape(Zr,[],1);
end