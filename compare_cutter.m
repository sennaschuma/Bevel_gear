% compare the real cutter and model cutter
% read real cutter
clc;
clear;
Setparameters;
% rot back
[m,n]=size(cutter.X);
p=roty(90)*[reshape(cutter.X,1,[]);reshape(cutter.Y,1,[]);reshape(cutter.Z,1,[])];
cutter.X=reshape(p(1,:),m,n);
cutter.Y=reshape(p(2,:),m,n);
cutter.Z=reshape(p(3,:),m,n);
% cutterの最小値を原点にする
cutter.Z=cutter.Z-min(min(cutter.Z));
load real_cutter1.mat
rotPoints(:,3)=rotPoints(:,3)-max(rotPoints(:,3))+33;
close all;

figure
surf(cutter.X,cutter.Y,cutter.Z)
shading interp
hold on

plot3(rotPoints(:,1),rotPoints(:,2),rotPoints(:,3),'.r'); % この時点でのデータをプロットする
hold off
xlabel('x');ylabel('y');zlabel('z');axis equal
legend('Current used cutter','Real cutter')