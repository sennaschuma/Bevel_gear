%% cutting progress
% plunging along tilt_angle_axis
%plunging in_logging
infeed_steps=10;
infeed=ones(infeed_steps,1)*machineset.plunginginfeed/10;
% for i=1:length(infeed)
i=11;infeed(end+1)=machineset.plunginginfeed;
cutter.Z=cutter.Z+infeed(i)*sin(machineset.machinerootangle);
cutter.X=cutter.X-infeed(i)*cos(machineset.machinerootangle);
cutter_center(3)=cutter_center(3)+infeed(i)*sin(machineset.machinerootangle);
cutter_center(1)=cutter_center(1)-infeed(i)*cos(machineset.machinerootangle);
MachineLog=WriteLog(MachineLog,rotz(RC)*cutter_center,cutter_angle,initial_cangle,"Plunging_In");

%plunging out 
cutter.Z=cutter.Z-infeed(i)*sin(machineset.machinerootangle);
cutter.X=cutter.X+infeed(i)*cos(machineset.machinerootangle);
cutter_center(3)=cutter_center(3)-infeed(i)*sin(machineset.machinerootangle);
cutter_center(1)=cutter_center(1)+infeed(i)*cos(machineset.machinerootangle);
MachineLog=WriteLog(MachineLog,rotz(RC)*cutter_center,cutter_angle,initial_cangle,"Plunging_out");



%plunging in
cutter.Z=cutter.Z+infeed(i)*sin(machineset.machinerootangle);
cutter.X=cutter.X-infeed(i)*cos(machineset.machinerootangle);
cutter_center(3)=cutter_center(3)+infeed(i)*sin(machineset.machinerootangle);
cutter_center(1)=cutter_center(1)-infeed(i)*cos(machineset.machinerootangle);


gearzmin=min(min(gear.Z));

% revser for check
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,-1*rad2deg(machineset.machinerootangle));
[gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,-1*rad2deg(machineset.machinerootangle));

% check from the x axis
Xi=griddata(reshape(cutter.Y,[],1),reshape(cutter.Z,[],1),reshape(cutter.X,[],1),...
            gear.Y,gear.Z);
index=find(gear.X>Xi);
gear.NewX=gear.X;
gear.NewX(index)=Xi(index);

gear.X=gear.NewX;


% revser back
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.machinerootangle));
[gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,rad2deg(machineset.machinerootangle));


gear.Z(gear.Z<gearzmin)=NaN;
% end
% figure(3);
hold on;
surf(cutter.X,cutter.Y,cutter.Z,'FaceColor','r','facealpha','0.5');shading interp
% contour3(gear.X,gear.Y,gear.Z,20,'Color','k');
surf(gear.X,gear.Y,gear.Z,'facecolor',[0.5,0.5,0.5]);
% plot3(cradle.centerpoint(1),cradle.centerpoint(2),cradle.centerpoint(3),'or','displayname','Cradle center');
% quiver3(cradle.centerpoint(1),cradle.centerpoint(2),cradle.centerpoint(3), ...
%         cradle.vector(1),cradle.vector(2),cradle.vector(3),'ShowArrowHead','on');
% legend('Cutting tool','Work gear','Cradle center')
xlabel('x [mm]');ylabel('y [mm]');zlabel('z [mm]');
zlim([-25,32])
xlim([0,65])
grid on
set(gca,'XMinorTick','on')
grid minor
% view(160,30)
view(90,45)
axis equal



save gear_data_rough gear

