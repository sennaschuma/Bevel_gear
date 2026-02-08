clc;
clear;
close all;



%% this is the main file for running the program

Setparameters;

close all;
%% position 1
figure(1);
hold on;
surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','b');
contour3(gear.X,gear.Y,gear.Z,20,'Color','k');


xlabel('x');ylabel('y');zlabel('z');
axis equal;shading interp;


%% initial machine setting from position 1
gear.Z=gear.Z-machineset.slidingbase;

% cutter.Z=cutter.Z+machineset.slidingbase;
cutter.Y=cutter.Y-machineset.radialdistance;% to the cradle
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.tiltangle)); % cutter shafter rotates along Y
cutter.X=cutter.X+machineset.workoffset;

cutter_center=cutter.povit;

% povit transmission
cutter_center(2)=cutter_center(2)-machineset.radialdistance;% to the cradle
cutter_center=roty(rad2deg(machineset.tiltangle))*cutter_center'; % cutter shafter rotates along Y
cutter_center(1)=cutter_center(1)+machineset.workoffset;
% 1st position for cutter center
cutter_center

%% set cradle as to cutter
cradle.centerpoint=[0 0 0]';
cradle.vector=[-1 0 0]';

cradle.centerpoint=roty(rad2deg(machineset.tiltangle))*cradle.centerpoint;
cradle.centerpoint(1)=cradle.centerpoint(1)+machineset.workoffset;

cradle.vector=roty(rad2deg(machineset.tiltangle))*cradle.vector;
% cradle.centerpoint
% cradle.vector
%%
figure(2);
hold on;
surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','b');
contour3(gear.X,gear.Y,gear.Z,20,'Color','k');
plot3(cradle.centerpoint(1),cradle.centerpoint(2),cradle.centerpoint(3),'or');
quiver3(cradle.centerpoint(1),cradle.centerpoint(2),cradle.centerpoint(3), ...
        cradle.vector(1),cradle.vector(2),cradle.vector(3),'ShowArrowHead','on');

xlabel('x');ylabel('y');zlabel('z');
axis equal;shading interp;

%% cutting progress
% plunging along z
Zinfeed=5;

% cutter moved for Z being Zinfeed, calculate the center that time
cutter_vecZ=[0,0,-1];
cutter_center2=cutter_vecZ*Zinfeed;
cutter_center2=roty(rad2deg(machineset.tiltangle))*cutter_center2';
% 2nd position for the cutter
cutter_center2=cutter_center2+cutter_center

cutter.Z=cutter.Z-Zinfeed;

gearzmin=min(min(gear.Z));

% revser for check
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,-1*rad2deg(machineset.tiltangle));
[gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,-1*rad2deg(machineset.tiltangle));

% check from the x axis
Xi=griddata(reshape(cutter.Y,[],1),reshape(cutter.Z,[],1),reshape(cutter.X,[],1),...
            gear.Y,gear.Z);
index=find(gear.X>Xi);
gear.NewX=gear.X;
gear.NewX(index)=Xi(index);
DX=abs(gear.X-gear.NewX);
gear.X=gear.NewX;

% revser back
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.tiltangle));
[gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,rad2deg(machineset.tiltangle));
% 

gear.Z(gear.Z<gearzmin)=NaN;

%
figure(3);
plot3(cutter_center(1),cutter_center(2),cutter_center(3),'ob');
plot3(cutter_center2(1),cutter_center2(2),cutter_center2(3),'or');
hold on;
surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','b','FaceAlpha',0.5);
contour3(gear.X,gear.Y,gear.Z,20,'Color','k');
% surf(gear.X,gear.Y,gear.Z,DX);


xlabel('x');ylabel('y');zlabel('z');
axis equal;shading interp;
view([90 50]);


%%
function [X,Y,Z]=mroty(X,Y,Z,ang)
[m,n]=size(X);

p=roty(ang)*[reshape(X,1,[]);reshape(Y,1,[]);reshape(Z,1,[])];
X=reshape(p(1,:),m,n);
Y=reshape(p(2,:),m,n);
Z=reshape(p(3,:),m,n);
end

function [X,Y,Z]=mrotz(X,Y,Z,ang)
[m,n]=size(X);

p=rotz(ang)*[reshape(X,1,[]);reshape(Y,1,[]);reshape(Z,1,[])];
X=reshape(p(1,:),m,n);
Y=reshape(p(2,:),m,n);
Z=reshape(p(3,:),m,n);
end

function [X,Y,Z]=mrotvector(X,Y,Z,ang,vector)
[m,n]=size(X);
ang=deg2rad(ang);
% rotationVector = ang * vector;

rotationMatrix = [cos(ang)+vector(1)^2*(1-cos(ang)),vector(1)*vector(2)*(1-cos(ang))-vector(3)*sin(ang),vector(1)*vector(3)*(1-cos(ang))+vector(2)*sin(ang);
                  vector(1)*vector(2)*(1-cos(ang))+vector(3)*sin(ang), cos(ang)-vector(2)^2*(1-cos(ang)), vector(2)*vector(3)*(1-cos(ang))-vector(1)*sin(ang);
                  vector(1)*vector(3)*(1-cos(ang))-vector(2)*sin(ang),vector(2)*vector(3)*(1-cos(ang))+vector(1)*sin(ang),cos(ang)+vector(3)^2*(1-cos(ang))];

p=rotationMatrix*[reshape(X,1,[]);reshape(Y,1,[]);reshape(Z,1,[])];
X=reshape(p(1,:),m,n);
Y=reshape(p(2,:),m,n);
Z=reshape(p(3,:),m,n);
end


