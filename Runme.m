clc;
clear;
close all;



%% this is the main file for running the program

%% Set Tool, Work, Machine parameters
Setparameters;
close all;

%% Plot initial position of tool and work
figure(Name="Inital Tool and Work Position");
hold on;
surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','b');
contour3(gear.X,gear.Y,gear.Z,20,'Color','k');
xlabel('x');ylabel('y');zlabel('z');
axis equal;shading interp;

initial_position=[0;0;300]; %Initial and Final Position
initial_angle=0; % Inital tool angle
initial_cangle=0;
MachineLog=WriteLog(MachineLog,initial_position,initial_angle,initial_cangle,"Initial and final position");
cutter_axis_vector=[1 0 0];
%% initial machine setting from position 1
%gear.Z=gear.Z-machineset.slidingbase;


cutter.Y=cutter.Y-machineset.radialdistance;% to the cradle
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.tiltangle)); % cutter shafter rotates along Y
cutter.Z=cutter.Z+machineset.slidingbase;
cutter.X=cutter.X+machineset.workoffset;

cutter_center=cutter.povit;
cutter_angle=-90; % degree 
% cutter_center
% povit transmission

% cutter center calculation
cutter_center(2)=cutter_center(2)-machineset.radialdistance;% to the cradle
cutter_center=roty(rad2deg(machineset.tiltangle))*cutter_center'; % cutter shafter rotates along Y
cutter_center(1)=cutter_center(1)+machineset.workoffset;
cutter_center(3)=cutter_center(3)+machineset.slidingbase;
cutter_axis_vector=(roty(rad2deg(machineset.tiltangle))*[1;0;0])';
cutter_axis_vector=normr(cutter_axis_vector);
cutter_angle=-rad2deg(acos(dot(cutter_axis_vector,[1 0 0],2)));
cutter_axis_vector=transpose(cutter_axis_vector);
MachineLog=WriteLog(MachineLog,cutter_center,cutter_angle,initial_cangle,"Position 1");
% cutter center calculation


% cutter_center
%% set cradle as to cutter
cradle.centerpoint=[0 0 0]';
cradle.vector=[-1 0 0]';

cradle.centerpoint=roty(rad2deg(machineset.tiltangle))*cradle.centerpoint;
cradle.centerpoint(1)=cradle.centerpoint(1)+machineset.workoffset;

cradle.vector=roty(rad2deg(machineset.tiltangle))*cradle.vector;
cradle.centerpoint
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
cutter.Z=cutter.Z-Zinfeed;
cutter_center(3)=cutter_center(3)-Zinfeed;
MachineLog=WriteLog(MachineLog,cutter_center,cutter_angle,initial_cangle,"Plunging_In");
cutter_center(3)=cutter_center(3)+Zinfeed;
MachineLog=WriteLog(MachineLog,cutter_center,cutter_angle,initial_cangle,"Plunging_out");
cutter_center(3)=cutter_center(3)-Zinfeed;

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
hold on;
surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','b','FaceAlpha',0.5);
contour3(gear.X,gear.Y,gear.Z,20,'Color','k');
% surf(gear.X,gear.Y,gear.Z,DX);


xlabel('x');ylabel('y');zlabel('z');
axis equal;shading interp;
view([90 50]);


% Generating flank
% convex flank
cradle.rotation=[0 deg2rad(0.2)];
 cradle.rotation=[0 deg2rad(0.4)];% for test
cradle.gearangle=0;
cradle.gearcutterrela=[];%rad
cradle.cutteranglei=0;
cradle.cuttertrajectory=[];
for angi=cradle.rotation(1):deg2rad(0.02):cradle.rotation(2)
    gearanglei=cradle.gearangle+angi;
    cradle.cutteranglei=cradle.cutteranglei+cradle.C./cradle.sixcof*[gearanglei gearanglei^2 gearanglei^3 gearanglei^4 gearanglei^5 gearanglei^6]';

    cradle.gearcutterrela=[cradle.gearcutterrela;gearanglei,cradle.cutteranglei];
%     cradle.cuttertrajectory=[cradle.cuttertrajectory;]
end


% begain to rolling
for i = 1:length(cradle.gearcutterrela)
    % rolling
    % rolling gear
    [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,rad2deg(cradle.gearcutterrela(i,1)));
    
    % rolling cutter
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint,rad2deg(cradle.gearcutterrela(i,2)), ...
                                            cradle.vector);

    % MachineLogにギヤとワークの回転を保存する
    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
        rad2deg(cradle.gearcutterrela(i,2)),cradle.vector);
    cutter_center=rotz(-sum(rad2deg(cradle.gearcutterrela(1:i,1))))*cutter_center;    
    [cutter_axis_vector(1),cutter_axis_vector(2),cutter_axis_vector(3)]=...
        mrotvector2(cutter_axis_vector(1),cutter_axis_vector(2),cutter_axis_vector(3),cradle.centerpoint,rad2deg(cradle.gearcutterrela(i,2)),cradle.vector);
    cutter_axis_vector=rotz(-sum(rad2deg(cradle.gearcutterrela(1:i,1))))*cutter_axis_vector;    
    cutter_axis_vector=normr(cutter_axis_vector');
    cutter_angle=-rad2deg(acos(dot(cutter_axis_vector,[1 0 0],2))); 
    MachineLog=WriteLog(MachineLog,cutter_center,cutter_angle,sum(rad2deg(cradle.gearcutterrela(1:i,1))),"Convex Rolling");




    % interect process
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


    % reverse cutter back
     [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint,-1*rad2deg(cradle.gearcutterrela(i,2)), ...
                                            cradle.vector);
    cutter_center=rotz(sum(rad2deg(cradle.gearcutterrela(1:i,1))))*cutter_center;     
    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
        -rad2deg(cradle.gearcutterrela(i,2)),cradle.vector);
    cutter_axis_vector=rotz(sum(rad2deg(cradle.gearcutterrela(1:i,1))))*cutter_axis_vector';    
    [cutter_axis_vector(1),cutter_axis_vector(2),cutter_axis_vector(3)]=...
        mrotvector2(cutter_axis_vector(1),cutter_axis_vector(2),cutter_axis_vector(3),cradle.centerpoint,-rad2deg(cradle.gearcutterrela(i,2)),cradle.vector);


%     % plot
%     figure(4);cla;
%     hold on;
%     surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','b','FaceAlpha',0.5);
%     contour3(gear.X,gear.Y,gear.Z,20,'Color','k');
%     title([rad2deg(cradle.gearcutterrela(i,1)),rad2deg(cradle.gearcutterrela(i,2))]);
%     xlabel('x');ylabel('y');zlabel('z');
%     view([90 50]);
%     axis equal;
%     pause(.5);
end


%% reverse convex flank
% cradle.rotation=[0 -deg2rad(0.4)];
cradle.rotation=[0 -deg2rad(0.4)];% for test
cradle.gearangle=0;
cradle.gearcutterrela=[];%rad
cradle.cutteranglei=0;
for angi=cradle.rotation(1):-deg2rad(0.01):cradle.rotation(2)
    gearanglei=cradle.gearangle+angi;
    cradle.cutteranglei=cradle.cutteranglei+cradle.C./cradle.sixcof*[gearanglei gearanglei^2 gearanglei^3 gearanglei^4 gearanglei^5 gearanglei^6]';

    cradle.gearcutterrela=[cradle.gearcutterrela;gearanglei,cradle.cutteranglei];
end


% begain to rolling
for i = 1:length(cradle.gearcutterrela)
    % rolling
    [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,rad2deg(cradle.gearcutterrela(i,1)));
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint,rad2deg(cradle.gearcutterrela(i,2)), ...
                                            cradle.vector);


    % MachineLogにギヤとワークの回転を保存する
    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
        rad2deg(cradle.gearcutterrela(i,2)),cradle.vector);
    cutter_center=rotz(-sum(rad2deg(cradle.gearcutterrela(1:i,1))))*cutter_center;    
    [cutter_axis_vector(1),cutter_axis_vector(2),cutter_axis_vector(3)]=...
        mrotvector2(cutter_axis_vector(1),cutter_axis_vector(2),cutter_axis_vector(3),cradle.centerpoint,rad2deg(cradle.gearcutterrela(i,2)),cradle.vector);
    cutter_axis_vector=rotz(-sum(rad2deg(cradle.gearcutterrela(1:i,1))))*cutter_axis_vector;    
    cutter_axis_vector=normr(cutter_axis_vector');
    cutter_angle=-rad2deg(acos(dot(cutter_axis_vector,[1 0 0],2))); 
    MachineLog=WriteLog(MachineLog,cutter_center,cutter_angle,sum(rad2deg(cradle.gearcutterrela(1:i,1))),"Concave Rolling");
    

    % interect process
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
    gear.Z(gear.Z<gearzmin)=NaN;

     % reverse cutter back     
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint, ...
                                            -1*rad2deg(cradle.gearcutterrela(i,2)), ...
                                            cradle.vector);

    cutter_center=rotz(sum(rad2deg(cradle.gearcutterrela(1:i,1))))*cutter_center;     
    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
        -rad2deg(cradle.gearcutterrela(i,2)),cradle.vector);
    cutter_axis_vector=rotz(sum(rad2deg(cradle.gearcutterrela(1:i,1))))*cutter_axis_vector';    
    [cutter_axis_vector(1),cutter_axis_vector(2),cutter_axis_vector(3)]=...
        mrotvector2(cutter_axis_vector(1),cutter_axis_vector(2),cutter_axis_vector(3),cradle.centerpoint,-rad2deg(cradle.gearcutterrela(i,2)),cradle.vector);

%     % plot
%     figure(4);cla;
%     hold on;
%     surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','b','FaceAlpha',0.5);
%     contour3(gear.X,gear.Y,gear.Z,20,'Color','k');
%     title([rad2deg(cradle.gearcutterrela(i,1)),rad2deg(cradle.gearcutterrela(i,2))]);
%     xlabel('x');ylabel('y');zlabel('z');
%     view([90 50]);
%     axis equal;
%     pause(.5);
end
MakeCode;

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


