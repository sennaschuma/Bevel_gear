% Generating flank

% % c1=0.6750000;
% c1=0.6750000;
% % c2=-0.005814;
% % c3=0.000598;
% % c4=-0.000997;
% % c5=0.000023;
% % c6=-0.000168;
% c2=-0.05814;
% c3=0.000598;
% c4=-0.0997;
% c5=0.000023;
% c6=-0.0168;
% % c2=0;c3=0;c4=0;c5=0;c6=0;
% 
% cradle.C=[c1 c2 c3 c4 c5 c6];
cradle.C=[0.6453388, -0.0556658, -1.519e-04, -0.0021085, 9.76e-05, 6.945e-04];
cradle.sixcof=factorial([1 2 3 4 5 6]);

cradle.rotation=[0 deg2rad(20)];
cradle.gearangle=deg2rad(0.0);
cradle.gearcutterrela=[];%rad
cradle.cutteranglei0=0;
rot_step = deg2rad(0.1);
% swivel angle
cradle.cutteranglei=cradle.C./cradle.sixcof*[cradle.gearangle cradle.gearangle^2 cradle.gearangle^3 cradle.gearangle^4 cradle.gearangle^5 cradle.gearangle^6]';
cradle.cuttertrajectory=[];
for angi=cradle.rotation(1):rot_step:cradle.rotation(2)
    gearanglei=cradle.gearangle+angi;
    cradle.cutteranglei=cradle.cutteranglei0+cradle.C./cradle.sixcof*[gearanglei gearanglei^2 gearanglei^3 gearanglei^4 gearanglei^5 gearanglei^6]';
    cradle.gearcutterrela=[cradle.gearcutterrela;gearanglei,cradle.cutteranglei];
%     cradle.cuttertrajectory=[cradle.cuttertrajectory;]
end

% begain to rolling
tic
for i = 2:length(cradle.gearcutterrela)
    % rolling gear
    [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,rad2deg(cradle.gearcutterrela(i,1)));
    % rolling cutter
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint,rad2deg(cradle.gearcutterrela(i,2)), ...
                                            cradle.vector);
    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
        rad2deg(cradle.gearcutterrela(i,2)),cradle.vector);
    cutter_angle=-atand(cutter_axis_vector(3)/cutter_axis_vector(1)); 
     % MachineLogにギヤとワークの回転を保存する
%      MachineLog=WriteLog(MachineLog,rotz(RC)*cutter_center,cutter_angle,-rad2deg(cradle.gearcutterrela(i,1))+20,"Concave Rolling1");
    MachineLog=WriteLog(MachineLog,rotz(RC)*cutter_center,cutter_angle,-rad2deg(rot_step),"Concave Rolling1");

    % interect process
    % revser for check
    [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,-1*rad2deg(machineset.machinerootangle));
    [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,-1*rad2deg(machineset.machinerootangle));
    
    % check from the x axis
    Xi=griddata(reshape(cutter.Y,[],1),reshape(cutter.Z,[],1),reshape(cutter.X,[],1),...
                gear.Y,gear.Z);
    index=find(gear.X>Xi);
    gear.NewX=gear.X;
    gear.NewX(index)=Xi(index);
    DX=abs(gear.X-gear.NewX);
    gear.X=gear.NewX;
    
    % revser back
    [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.machinerootangle));
    [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,rad2deg(machineset.machinerootangle));
    gear.Z(gear.Z<gearzmin)=NaN;

    % reverse cutter back
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint,-1*rad2deg(cradle.gearcutterrela(i,2)), ...
                                            cradle.vector);
%     cutter_center=rotz(sum(rad2deg(cradle.gearcutterrela(1:i,1))))*cutter_center;     
    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
        -rad2deg(cradle.gearcutterrela(i,2)),cradle.vector);
     % reverse gear back
    [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,-rad2deg(cradle.gearcutterrela(i,1)));


end
toc
%      % reverse gear back
%     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,20);

    figure(5)
    surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','r','FaceAlpha',0.5);
    hold on
    contour3(gear.X,gear.Y,gear.Z,20,'Color','g');
    xlabel('x');ylabel('y');zlabel('z');
    view([90 50]);
    axis equal;
    hold off;

    save gear_data_finish gear