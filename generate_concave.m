%% generate concave ucg

% import rolling condition, roll direction from heel to toe
cradle.rotation=[0 -deg2rad(36)];

% total time per teeth
simu.time = (cradle.rotation(2)-cradle.rotation(1))/(work.rotatespeed);% s

% resolution of roll, period of a blade in one rotation
work.degconvex=-work.rotatespeed*simu.timeres/10;% one move within 0.1s


% cradle.C=[c1 c2 c3 c4 c5 c6];
cradle.C=[0.6453388, -0.0556658, -1.519e-04, -0.0021085, 9.76e-05, 6.945e-04];
cradle.sixcof=factorial([1 2 3 4 5 6]);

cradle.gearangle=0;
cradle.gearcutterrela=[];%rad
cradle.cutterangleix=0;
chip_x=[];

for angi=cradle.rotation(1):work.degconvex:cradle.rotation(2)% vectors increasing by 0.01 deg
    gearanglei=cradle.gearangle+angi;
    cradle.cutteranglei=cradle.cutterangleix+cradle.C./cradle.sixcof*[gearanglei gearanglei^2 gearanglei^3 gearanglei^4 gearanglei^5 gearanglei^6]';
    cradle.gearcutterrela=[cradle.gearcutterrela;gearanglei,cradle.cutteranglei];
end


% parameters out of generating loop
% initial force
F.tcinall=[];F.tcoutall=[];F.fcoutall=[];F.rcoutall=[];
F.fcinall=[];
F.rcinall=[];
% initial ucg
% initial contact area
dA.intotal=[];
dA.outtotal=[];

% plot
n = length(cradle.gearcutterrela); % 6 个点
hue_values = linspace(0, 1, n); % 绿色 (1/3) -> 紫色 (5/6) 在 HSV 颜色空间
colors = hsv2rgb([hue_values(:), ones(n,1), ones(n,1)]); % 转换到 RGB

% % video record
% FileDir = fullfile(pwd,'cutting_chip','ucg_concave');
% videoname=sprintf('%s',FileDir);
% v=VideoWriter(videoname,'Motion JPEG AVI');
% v.FrameRate = 5;
% open(v);
%% begain to rolling
% for i = 1:5
theta0=0;
% for iroll=2:length(cradle.gearcutterrela)
% for iroll=129:length(cradle.gearcutterrela)
iroll=2;
    % rolling
    [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,rad2deg(cradle.gearcutterrela(iroll,1)));
    % edge at (i-1)th position
    [n,m]=size(cutter.X);
    % eccentric error
    thetaduringpass=-cutterq.rotatespeed*simu.timeres/10*1+theta0;
    e0=5e-3;
    rt=[e0*cos(thetaduringpass);e0*sin(thetaduringpass);0;1];

    % cutter plane to cartesian
    Tc = [ rotatePlane(cradle.vector,[0,0,1]),         zeros(3,1);
      zeros(1,3),      1      ];
    rt=Tc*rt;
    Tec=[1,0,0,rt(1);0,1,0,rt(2);0,0,1,0;0,0,0,1];
    cutterXYZ=[reshape(cutter.X,[],1),reshape(cutter.Y,[],1),reshape(cutter.Z,[],1),ones(n*m,1)]';
    cutterXYZ=Tec*cutterXYZ;
    cutter.X=reshape(cutterXYZ(1,:),n,m);
    cutter.Y=reshape(cutterXYZ(2,:),n,m);
    cutter.Z=reshape(cutterXYZ(3,:),n,m);

    % edge size n*3m;
    edge_ori=[reshape(cutter.X,[],1),reshape(cutter.Y,[],1),reshape(cutter.Z,[],1)];
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint,rad2deg(cradle.gearcutterrela(iroll,2)), ...
                                            cradle.vector);


    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
            rad2deg(cradle.gearcutterrela(iroll,2)),cradle.vector);  
    

    % interect process, in or out
    % revser for check
    [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,-1*rad2deg(machineset.machinerootangle));
    [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,-1*rad2deg(machineset.machinerootangle));
    
    % check from the x axis, smaller x replaced
    Xiin=griddata(reshape(cutter.Y(:,1:end/2),[],1),reshape(cutter.Z(:,1:end/2),[],1),reshape(cutter.X(:,1:end/2),[],1),...
                gear.Y,gear.Z);
    % Xiout=griddata(reshape(cutter.Y(:,end/2+1:end),[],1),reshape(cutter.Z(:,end/2+1:end),[],1),reshape(cutter.X(:,end/2+1:end),[],1),...
    %         gear.Y,gear.Z);
    Xi=griddata(reshape(cutter.Y,[],1),reshape(cutter.Z,[],1),reshape(cutter.X,[],1),...
        gear.Y,gear.Z);

    index=find(gear.X>Xi);
    indexin=find(gear.X>Xiin);
    indexout=setdiff(index,indexin);% the left part in index except indexin

    gear.NewX=gear.X;
    % gear.NewXin=gear.X;gear.NewXout=gear.X;
    gear.NewX(index)=Xi(index);
    % gear.NewXin(indexin)=Xiin(indexin);
    % gear.NewXout(indexout)=Xiout(indexout);

    %% Draw chip 
    XW_bef=gear.X;XW_aft=gear.NewX;
    % XW_aftin=gear.NewXin;XW_aftout=gear.NewXout;
    nochip_index.x=find(abs(XW_bef-XW_aft)<5*10^(-4)); %% non UCG area
    % nochip_index.xin=find(abs(XW_bef-XW_aftin)<5*10^(-4)); %% non UCG area
    % nochip_index.xout=find(abs(XW_bef-XW_aftout)<5*10^(-4)); %% non UCG area

    % XW_aftin(nochip_index.xin) = nan;
    % XW_aftout(nochip_index.xout) = nan;
    XW_aft(nochip_index.x) = nan;
    XW_bef(nochip_index.x) = nan; 
    
    DX=abs(XW_bef-XW_aft);% the difference between ith roll and (i-1)th roll
    % DX=pdist2(XW_bef,XW_aft,'euclidean','Smallest',1);% the difference between ith roll and (i-1)th roll
%     chip_x=[chip_x;DX];



    gear.X=gear.NewX;
    gear.aY=gear.Y;gear.bY=gear.Y;gear.cY=gear.Y;
    gear.aZ=gear.Z;gear.bZ=gear.Z;gear.cZ=gear.Z;
  
    % revser back
    [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.machinerootangle));
    [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,rad2deg(machineset.machinerootangle));
    [XW_aft,gear.aY,gear.aZ]=mroty(XW_aft,gear.aY,gear.aZ,rad2deg(machineset.machinerootangle));
    [XW_bef,gear.cY,gear.cZ]=mroty(XW_bef,gear.cY,gear.cZ,rad2deg(machineset.machinerootangle));
    % [DX,gear.bY,gear.bZ]=mroty(DX,gear.bY,gear.bZ,rad2deg(machineset.machinerootangle));
    gear.Z(gear.Z<gearzmin)=NaN;
    
%%  draw fix the cut position 
     % reverse gear back  
     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     % [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [cutter.X,cutter.Y,cutter.Z]=mrotz(cutter.X,cutter.Y,cutter.Z,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotz(cutter_center(1),...
         cutter_center(2),cutter_center(3),-rad2deg(cradle.gearcutterrela(iroll,1)));  

     % edge at ith position
    edge_move=[reshape(cutter.X,[],1),reshape(cutter.Y,[],1),reshape(cutter.Z,[],1)];
     %% cutting direction, try to calculate the instaneous rake
     % roll direction
     roll.displacement=edge_move-edge_ori;
     roll.dir=normr(roll.displacement);
     % roll speed
     roll.velocity=roll.displacement/0.1;% mm/s
     % function to define tangent vector to cutter periphery, edge.diameter
     [edge.inivelocitydir,edge.diameter]=tangent_periphery(edge_move,cutter_center,cutter_axis_vector);% pointsnum*3
     edge.realvelocitydir=normr(edge.inivelocitydir*cutterq.rotatespeed+roll.dir.*roll.velocity);
     % normal vector of the edge, ~(s,u)
     edge.move3=reshape(edge_move,n,m,3);
     edge.normal=zeros(n,m,3);
     for ix=1:n
             v1=squeeze(edge.move3(ix,round(m/2),:)-edge.move3(ix,1,:));
             v2=squeeze(edge.move3(ix,end,:)-edge.move3(ix,1,:));
             edgen=normr(cross(v1/norm(v1),v2/norm(v2))')';
             edge.normal(ix,:,:)=repmat(reshape(edgen,[1,1,3]),[1,m,1]);
     end

     % surf(edge.move3(:,:,1),edge.move3(:,:,2),edge.move3(:,:,3),'facecolor','g','facealpha',0.5);
     % axis equal


%      % plot cutter, row index = edge index
%      surf(cutter.X,cutter.Y,cutter.Z,'facecolor','g','facealpha',0.5);
% %     plot3(cutter.X(25,:),cutter.Y(25,:),cutter.Z(25,:),'Color',colors(i,:))
% %     surf(cutter.X,cutter.Y,cutter.Z,'facecolor','none','edgecolor',colors(i,:));
%     plot3(edge_move(:,1),edge_move(:,2),edge_move(:,3),'b.');
%     quiver3(edge_move(:,1),edge_move(:,2),edge_move(:,3),...
%         edge.realvelocitydir(:,1),edge.realvelocitydir(:,2),edge.realvelocitydir(:,3),'r')

     % reduced gear, gear flank
    [ng,mg]=size(gear.X);% 318x7126
    regear.X=gear.X(:,round(mg/2-mg/8):round(mg/2+mg/8));
    regear.Y=gear.Y(:,round(mg/2-mg/8):round(mg/2+mg/8));
    regear.Z=gear.Z(:,round(mg/2-mg/8):round(mg/2+mg/8));% reduce 1/4 matrix size
    % [regear.Xr,regear.Yr,regear.Zr]=extract_machined_shape(regear);

    % regear.Xr(isinf(regear.Xr) | isnan(regear.Xr)) = [];regear.Xr=regear.Xr';
    % regear.Yr(isinf(regear.Yr) | isnan(regear.Yr)) = [];regear.Yr=regear.Yr';
    % regear.Zr(isinf(regear.Zr) | isnan(regear.Zr)) = [];regear.Zr=regear.Zr';

%      %% force , ucg and M in one rot
    [F,s,dA,edge]=cal_chip_profile_incline_seperate_edge_iso(XW_aft,XW_bef,indexin,indexout,gear,cutter,edge,machineset,simu,F,dA);
    % [F,s,dA,edge,M,Hv]=cal_chip_profile_incline_seperate_edge(XW_aft,XW_bef,indexin,indexout,gear,cutter,edge,machineset,simu,F,dA);
    % cal_chip_profile_incline_seperate_edge;

    % fill the no cut period
    nocutin=nan(0.2*pi/cutter.meshresotheta-length(F.tcin),1);
    nocutout=nan(0.2*pi/cutter.meshresotheta-length(F.tcout),1);
    % cat in all matrix, consider in time series
    F.tcinall=cat(1,F.tcinall,[F.tcin;nocutin]);
    F.fcinall=cat(1,F.fcinall,[F.fcin;nocutin]);
    F.rcinall=cat(1,F.rcinall,[F.rcin;nocutin]);
    F.tcoutall=cat(1,F.tcoutall,[F.tcout;nocutout]);
    F.fcoutall=cat(1,F.fcoutall,[F.fcout;nocutout]);
    F.rcoutall=cat(1,F.rcoutall,[F.rcout;nocutout]);
    % cat contact area
    dA.intotal=cat(1,dA.intotal,[dA.int;nocutin]);
    dA.outtotal=cat(1,dA.outtotal,[dA.outt;nocutout]);

%     % % plot
%     % figure
%     % hold on
%     % plot(simu.timeforce(1:end/2),F.tcin,'b-');
%     % plot(simu.timeforce(1:end/2),F.fcin,'r-');
%     % plot(simu.timeforce(1:end/2),F.rcin,'k-');
%     % plot(simu.timeforce(end/2+1:end),F.tcout,'b-');
%     % plot(simu.timeforce(end/2+1:end),F.fcout,'r-');
%     % plot(simu.timeforce(end/2:end),F.rcout,'k-');
%     % 
%     % hold off
%     % % legend('Ftc','Ffc','Frc')
%     % ylabel('Cutting force (N)')
%     % xlabel('Time (s)')
% 
% 
% 
%      % % tool-chip interface
%      [~]=cal_tool_chip_interface(edge,s,iroll);
%      % % san, tu, t, one moment of s
%      % cal_tool_chip_interface;





    % % plot to see the overview
    % figure(2)
    % % surf(gear.X,gear.Y,gear.Z);shading interp;
    % surf(regear.X,regear.Y,regear.Z);shading interp;axis equal
    % % plot3(regear.X,regear.Y,regear.Z,'g.')
    % 
    % hold on;
    % plot3(edge.intersect(:,:,1),edge.intersect(:,:,2),edge.intersect(:,:,3),'k.')
    % plot3(s.aft(:,:,1),s.aft(:,:,2),s.aft(:,:,3),'r.')
    % plot3(s.bef(:,:,1),s.bef(:,:,2),s.bef(:,:,3),'b.')
    % axis equal
    % view([90,45])
    % legend('Gear flank','Cutting edge','nth pass cut','(n-1)th pass cut')
    % 
    % % % temperature
    % % cal_worktemp(s,gear);% s=ucg=heat source, gear=3d surface space

    
    % % plot cutter gear
    % figure(2);cla
    % % surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','r','FaceAlpha',0.5);
    % hold on
    % surf(regear.X,regear.Y,regear.Z,'EdgeColor','none','facecolor',[0.5,0.5,0.5])
    % % surf(gear.X,gear.Y,gear.Z,'edgecolor','none');shading interp
    % % surf(cutter.X(1:end/2,:),cutter.Y(1:end/2,:),cutter.Z(1:end/2,:),'facecolor','b','facealpha',0.2,'edgecolor','none')
    % % surf(cutter.X(end/2+1:end,:),cutter.Y(end/2+1:end,:),cutter.Z(end/2+1:end,:),'facecolor','b','facealpha',0.2,'edgecolor','none')

    % %% plot ucg
    % C=DX;% chip thickness
    % surf(XW_aft,gear.aY,gear.aZ,C,'EdgeColor','none');
    % clim([0 max(max(C))])
    % colormap jet;colorbar
    % legend('Gear flank','UCG')
    % xlabel('x [mm]');ylabel('y [mm]');zlabel('z [mm]');
    % view([90 45]);
    % axis equal;
    % hold off;
    % pause(.5)

    % % plot ucg video
    % FigH=figure;
    % surf(regear.X,regear.Y,regear.Z,'FaceColor',[0.5,0.5,0.5],'EdgeColor','none')
    % colormap jet
    % colorbar
    % hold on
    % C=DX;% chip thickness
    % surf(XW_aft,gear.aY,gear.aZ,C,'EdgeColor','none');
    % % clim([0 max(max(C))])
    % clim([0 0.35]);
    % colormap jet;colorbar
    % grid minor
    % view(90,45)
    % xlabel('X');
    % ylabel('Y');
    % zlabel('Z');
    % legend('Gear flank','UCG','location','south')
    % % axis tight manual
    % axis equal
    % set(gca,'xticklabel',[],'yticklabel',[],'zticklabel',[],'fontsize',12);
    % % savefig
    % FilePre = sprintf('%s-%d', 'ucg', iroll);
    % print(FigH, fullfile(FileDir, [FilePre '.png']), '-r300', '-dpng')
    % img=imread(fullfile(FileDir, [FilePre '.png']));
    % writeVideo(v,img)




     % return to gear cut position  
     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,rad2deg(cradle.gearcutterrela(iroll,1)));
     [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,rad2deg(cradle.gearcutterrela(iroll,1)));
     [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,rad2deg(cradle.gearcutterrela(iroll,1)));
     [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,rad2deg(cradle.gearcutterrela(iroll,1)));
     [cutter.X,cutter.Y,cutter.Z]=mrotz(cutter.X,cutter.Y,cutter.Z,rad2deg(cradle.gearcutterrela(iroll,1)));
     [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotz(cutter_center(1),...
         cutter_center(2),cutter_center(3),rad2deg(cradle.gearcutterrela(iroll,1)));  


     % reverse cutter back (disable to see finished position)     
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint, ...
                                            -1*rad2deg(cradle.gearcutterrela(iroll,2)), ...
                                            cradle.vector);

    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
        -rad2deg(cradle.gearcutterrela(iroll,2)),cradle.vector);

     % reverse gear back  (disable to see finished position)
     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,-rad2deg(cradle.gearcutterrela(iroll,1))); 


     % 
     % XW_aft(isinf(XW_aft) | isnan(XW_aft)) = [];
     % DX(isinf(DX) | isnan(DX)) = [];
         % draw for confirm, cutter movement, ucg
     % close all

% end
% 
% close(v);
% disp(['Video saved as ', videoname]);

%% visualize
% total time
simu.timeforcetotalinm=linspace(simu.timeout2in,-simu.timeres*iroll/cutterq.num,size(F.tcinall,1))';
simu.timeforcetotaloutm=linspace(0,-simu.timeres*iroll/cutterq.num+simu.timeout2in,size(F.tcinall,1))';
% total gear rotation angle
simu.gearrotateangleinm=linspace(work.degconvex/2,cradle.gearcutterrela(iroll),size(F.tcinall,1))';
simu.gearrotateangleoutm=linspace(0,cradle.gearcutterrela(iroll)-work.degconvex/2,size(F.tcinall,1))';

% plot force
figure
hold on
% plot(simu.gearrotateangleinm,F.rcinall,'b-')
% plot(simu.gearrotateangleoutm,F.rcoutall,'r-')
plot(simu.timeforcetotaloutm,F.tcoutall,'r-')
plot(simu.timeforcetotalinm,F.tcinall,'b-')
hold off
% xlim([-0.35 0])
pbaspect([3 1 1])
set(gca,'fontsize',12)
legend('Outter blade','inner blade','location','northwest')


% save csv
maxlen = max(length(simu.timeforcetotalinm), length(simu.timeforcetotaloutm));
pad = @(x) [x; zeros(maxlen - length(x), 1)];

T_forceconcave = table( ...
    pad(simu.timeforcetotalinm), pad(F.tcinall), pad(F.fcinall), pad(F.rcinall), ...
    pad(simu.timeforcetotaloutm), pad(F.tcoutall), pad(F.fcoutall), pad(F.rcoutall),...
    'VariableNames', {'Time1', 'TangentialForceIn', 'FeedForceIn', 'RadialForceIn',...
    'Time2', 'TangentialForceOut', 'FeedForceOut', 'RadialForceOut'});
writetable(T_forceconcave,'force_concave_150x2.0_iso.csv'); 

% % plot contact area
% figure
% hold on
% plot([0;simu.gearrotateangleinm],[0;dA.intotal],'b-')
% plot([0;simu.gearrotateangleoutm],[0;dA.outtotal],'r-')
% % plot([simu.timeforcetotalinp;0],[0;dA.intotal],'b-')
% % plot([simu.timeforcetotaloutp;0],[0;dA.outtotal],'r-')
% hold off
% xlim([-0.314, 0])
% ylim([0, 0.5])
% box on
% % xlabel('Time (s)');
% xlabel('Gear rotation angle (rad)');
% ylabel('Contact area (mm^2)')
% pbaspect([3,1,1])
% set(gca,'fontsize',14,'LineWidth',1.0)
% legend('Inner blade','Outter blade','location','northwest')