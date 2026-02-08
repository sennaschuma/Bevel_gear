% read real cutter
clc;

fv = stlread('cutter_tome.stl'); % Read STL data 
points=round(fv.Points,3); % 各点を三桁に丸める
points=unique(points,'rows'); % 丸めた結果重複したやつを削除する
plot3(points(:,1),points(:,2),points(:,3),'ob'); % この時点でのデータをプロットする

%% STLまんまだと取得点がすくないため、線形補完する
[theta,rho]=cart2pol(points(:,1),points(:,2)); % 円筒座標系に投射する
theta=round(theta,4); % 四桁に丸める
index=find(theta==0); %theta=0(つまりxz平面)  の部分を見つける。 
z=points(:,3);
[x,y]=pol2cart(theta(index),rho(index)); 
z=z(index);
plot3(x,y,z);
% noindex=find(x~=49.2110);
% xm=[x(noindex); 49.700; 49.477; 49.250];ym=[y(noindex); 0; 0; 0];zm=[z(noindex); 33; 32.847; 32.614];
% lr_new=[xm ym zm];
lr_new=[x y z];
lr_new=sortrows(lr_new);
% xm=lr_new(:,1);ym=lr_new(:,2);zm=lr_new(:,3);
xm=lr_new(3:end-1,1);ym=lr_new(3:end-1,2);zm=lr_new(3:end-1,3);
plot3(xm,ym,zm,'ro')
% control cutter mesh reso
% p=interparc(25,xm,ym,zm,'linear'); %線形補完する
p=interparc(250,xm,ym,zm,'linear'); %線形補完する
hold on;
plot3(p(:,1),p(:,2),p(:,3),'or'); 
%% 最終的にpが使用するxz平面上のcutter profileとなる。

axis equal;

%% project on actual cutter plane
tool.rakeangle=deg2rad(6);
tool.inclineangle=deg2rad(20);
n_target=rotz(rad2deg(tool.inclineangle))*rotx(rad2deg(tool.rakeangle))*[0,1,0]';
n_targetn=normr(n_target')';

%% projection method pproj=p−(p⋅n)n. n is the normalized target vector 
p_actual = zeros(size(p)); % allocate

for i = 1:size(p_actual,1)
    pI = p(i, :)';         % column vector
    radius0=sqrt(pI(1)^2+pI(2)^2);
    dist_along_n = dot(pI, n_targetn);   % scalar
    p_proj = pI - dist_along_n * n_targetn;
    radius=sqrt(p_proj(1)^2+p_proj(2)^2);
    alpha=radius0/radius;% scalling to have the same radius
    p_projr=[alpha*p_proj(1),alpha*p_proj(2),pI(3)];% the same z
    p_actual(i, :) = p_projr'; % store row
end

[theta0,rho0]=cart2pol(p(:,1),p(:,2));% theta=0 plane
[theta1,rho1]=cart2pol(p_actual(:,1),p_actual(:,2));
rotangle=max(theta1);
p_actualr=(rotz(-rad2deg(rotangle))*p_actual')';
indx=find(p(:,1)>1);indx2=find(p_actualr(:,1)>1);
close all
% figure("Name",'Initial cutter and actural')
plot3(p(indx,1),p(indx,2),p(indx,3),'b-','linewidth',3.5);
hold on
plot3(p_actualr(indx2,1),p_actualr(indx2,2),p_actualr(indx2,3),'r-','linewidth',3.5);
% hold off
axis equal
view([1,0,0])
atand((max(p_actualr(indx2,2))-min(p_actualr(indx2,2)))/...
    (max(p_actualr(indx2,3))-min(p_actualr(indx2,3))));

% view([cosd(30),sind(30),0])
% xlim([45,53])
% zlim([-34,-22])
% ylim([-2,0])













