% %% Plot initial position of tool and work
% figure("Name","Inital Tool and Work Position");
% hold on;
% surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','b','facealpha','0.5');
% % contour3(gear.X,gear.Y,gear.Z,20,'Color','k');
% surf(gear.X,gear.Y,gear.Z,'facecolor',[0.5,0.5,0.5],'edgecolor','none');
% hold off
% xlabel('x');ylabel('y');zlabel('z');
% axis equal;
% legend('Cutting tool','Work gear')


initial_position=[10;0;30]; %Initial and Final Position
initial_angle=rad2deg(machineset.machinerootangle); % Inital tool angle
initial_cangle=0;
MachineLog=WriteLog(MachineLog,initial_position,initial_angle,initial_cangle,"Initial and final position");
cutter_axis_vector=[1 0 0];
%% initial machine setting from position 1
% Cutter位置を計算する.
Setparameters_cal_tool_position;

cutter.Y=cutter.Y+gear.pitchY;
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.machinerootangle)); % cutter shafter rotates along Y
cutter.Z=cutter.Z+gear.pitchZ;
cutter.X=cutter.X+gear.pitchX;

cutter_center=cutter.povit;
cutter_angle=-90; % degree 
% povit transmission

% cutter center calculation 
cutter_center(2)=cutter_center(2)+gear.pitchY;
cutter_center=roty(rad2deg(machineset.machinerootangle))*cutter_center'; % cutter shafter rotates along Y
cutter_center(1)=cutter_center(1)+gear.pitchX;
cutter_center(3)=cutter_center(3)+gear.pitchZ;
cutter_center;
% cutter axis calculation
cutter_axis_vector=(roty(rad2deg(machineset.machinerootangle))*[1;0;0])';
cutter_axis_vector=normr(cutter_axis_vector);
cutter_angle=-rad2deg(acos(dot(cutter_axis_vector,[1 0 0],2)));
cutter_axis_vector=transpose(cutter_axis_vector);

% figure("Name","3nd Tool and Work Position");
% hold on;
% surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','b');
% contour3(gear.X,gear.Y,gear.Z,20,'Color','k');
% 
% plot3(cutter_center(1),cutter_center(2),cutter_center(3),'or');
% % plot3(cradle.centerpoint(1),cradle.centerpoint(2),cradle.centerpoint(3),'sr');
% xlabel('x');ylabel('y');zlabel('z');
% view([0,-1,0])
% axis equal;shading interp;

%% set cradle as to cutter
% Cradle中心位置を計算する．
% inital
cradle.centerpoint=[0 0 0]';

%% cross center position
gear.totalthickness=18.4139;
crosz=machineset.mountingdistance-gear.totalthickness+machineset.machinecentercrosspoint;
conedistancetocros=crosz/cos(machineset.machinerootangle);

% cradle.centerpoint=roty(rad2deg(machineset.machinerootangle))*cradle.centerpoint;
% z
phi=machineset.radialdistance*(gear.pitchY/(gear.pitchY-machineset.workoffset));
% cradle.centerpoint(3) along root plane
cradle.centerpoint(3)=cradle.centerpoint(3)+sqrt(phi^2-gear.pitchY^2)+gear.pitchY*tan(deg2rad(gear.helixangle))-0.5*gear.facewidth;
cradle.centerpoint(1)= (cradle.centerpoint(3)-conedistancetocros)*sin(machineset.machinerootangle);
cradle.centerpoint(3)=cradle.centerpoint(3)*cos(machineset.machinerootangle);
% cradle.centerpoint=roty(rad2deg(-machineset.machinerootangle))*cradle.centerpoint;

% y
cradle.centerpoint(2)=cradle.centerpoint(2)+machineset.workoffset; %workoffset
cradle.centerpoint


% cradle axis
cradle.vector=[1 0 0]';
cradle.vector=(roty(rad2deg(machineset.machinerootangle))*cradle.vector)';
cradle.vector=normr(cradle.vector);


%% cutter axis, tilt out of pitch plane by swivel angle and tilt angle
% direction of tilt axis
% axis between cradlecenter and cuttercenter
tilt_axisa=normr((cradle.centerpoint-cutter_center)');
% 以刀具中心为旋转中心，刀具轴为旋转方向
tilt_axisb=zeros(1,3);
[tilt_axisb(1),tilt_axisb(2),tilt_axisb(3)]=mrotvector(tilt_axisa(1),tilt_axisa(2),tilt_axisa(3),...
    rad2deg(machineset.swivelangle),cutter_axis_vector');
tilt_axisb=normr(tilt_axisb);
% 以刀具中心为旋转中心，tilt axis为旋转方向
[cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cutter_center,...
    rad2deg(machineset.tiltangle),tilt_axisb);

% 旋转刀具轴
[cutter_axis_vector(1),cutter_axis_vector(2),cutter_axis_vector(3)]=mrotvector(cutter_axis_vector(1),cutter_axis_vector(2),cutter_axis_vector(3),...
    rad2deg(machineset.tiltangle),tilt_axisb);
cutter_axis_vector=(normr(cutter_axis_vector'))';
cutter_axis_vector

atand(cutter_axis_vector(3)/cutter_axis_vector(1))
% atand(cutter_axis_vector(2)/sqrt(cutter_axis_vector(1)^2+cutter_axis_vector(3)^2))
RC=-atand(cutter_axis_vector(2)/cutter_axis_vector(1));
rotz(RC)

%% ギリギリ当たらない位置を探す,ここ同じ条件でも実行した結果は違うことはある, counter_z
res_z=1.0;
O5001_Initialpositioning_FindZ;
res_z=0.1;
O5001_Initialpositioning_FindZ;
% res_z=0.01;
% O5001_Initialpositioning_FindZ;
% % res_z=0.001;
% % O5001_Initialpositioning_FindZ;
% % counter_z=0.5990;

% %% if counter_z is known, use the below program
% % counter_z=0.500;% tome cutter position
% counter_z=-5.08+0.32-0.02;
cutter_center(3)=cutter_center(3)+counter_z*sin(machineset.machinerootangle);
cutter_center(1)=cutter_center(1)-counter_z*cos(machineset.machinerootangle);
cutter.Z=cutter.Z+counter_z*sin(machineset.machinerootangle);
cutter.X=cutter.X-counter_z*cos(machineset.machinerootangle);


% retract position
MachineLog=WriteLog(MachineLog,rotz(RC)*[cutter_center(1)+15.0*cos(machineset.machinerootangle);cutter_center(2);initial_position(3)],cutter_angle,initial_cangle,"Position 1_XY");
MachineLog=WriteLog(MachineLog,rotz(RC)*[cutter_center(1)+15.0*cos(machineset.machinerootangle);cutter_center(2);cutter_center(3)-15.0*sin(machineset.machinerootangle)],cutter_angle,initial_cangle,"Position 1_Retract");
MachineLog=WriteLog(MachineLog,rotz(RC)*cutter_center,cutter_angle,initial_cangle,"Position 1");


%%
figure(2);
hold on;
surf(cutter.X,cutter.Y,cutter.Z,'FaceColor','b','facealpha','0.5');
% contour3(gear.X,gear.Y,gear.Z,20,'Color','k');
% surf(gear.X,gear.Y,gear.Z,'facecolor',[0.5,0.5,0.5]);

% plot3(cradle.centerpoint(1),cradle.centerpoint(2),cradle.centerpoint(3),'or','displayname','Cradle center');
% quiver3(cradle.centerpoint(1),cradle.centerpoint(2),cradle.centerpoint(3), ...
%         cradle.vector(1),cradle.vector(2),cradle.vector(3),'ShowArrowHead','on');
% legend('Cutting tool','Work gear','Cradle center')
xlabel('x [mm]');ylabel('y [mm]');zlabel('z [mm]');
axis equal;
% title("Cutter center X:"+num2str(cutter_center(1))+"Y:"+num2str(cutter_center(2))+"Z"+num2str(cutter_center(3)));
zlim([-25,32])
% ylim([-37.265,37.265])
xlim([0,65])
grid on
set(gca,'XMinorTick','on')
grid minor
view(160,30)
% min(min(gear.Y))

