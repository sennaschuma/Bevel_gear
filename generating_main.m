%% generating gear
% after plunge and rotate to the generate position
% load('05000-05002-20250206.mat')
% load('05000-05003-20250318-coarsetool-finework-duplex.mat')
load('05000-05003-20250320-finetool-finework-duplex.mat')

% before generation
figure(1)
% surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','r','FaceAlpha',0.5);
hold on
surf(cutter.X(1:end/2,:),cutter.Y(1:end/2,:),cutter.Z(1:end/2,:),'facecolor','b','facealpha',0.2,'edgecolor','none')
surf(cutter.X(end/2+1:end,:),cutter.Y(end/2+1:end,:),cutter.Z(end/2+1:end,:),'facecolor','b','facealpha',0.2,'edgecolor','none')

surf(gear.X,gear.Y,gear.Z,'facecolor',[0.5,0.5,0.5],'edgecolor','none');
xlabel('x');ylabel('y');zlabel('z');
view([90 45]);grid minor
axis equal;
% hold off;

% roll ratio
c1=0.6750000;
c2=-0.05814;
c3=0.000598;
c4=-0.0997;
c5=0.000023;
c6=-0.0168;
% c2=0;c3=0;c4=0;c5=0;c6=0;

cradle.C=[c1 c2 c3 c4 c5 c6];
cradle.sixcof=factorial([1 2 3 4 5 6]);

% import rolling condition, roll direction from heel to toe
cradle.rotation=[0 deg2rad(40)];

% total time per teeth
simu.time = (cradle.rotation(2)-cradle.rotation(1))/(-work.rotatespeed);% s

% resolution of roll
work.degconvex=work.rotatespeed/10;% one move within 0.1s

cradle.gearangle=0;
cradle.gearcutterrela=[];%rad
cradle.cutterangleix=0;
chip_x=[];
for angi=cradle.rotation(1):10*work.degconvex:cradle.rotation(2)% vectors increasing by 0.01 deg
    gearanglei=cradle.gearangle+angi;
    cradle.cutteranglei=cradle.cutterangleix+cradle.C./cradle.sixcof*[gearanglei gearanglei^2 gearanglei^3 gearanglei^4 gearanglei^5 gearanglei^6]';
    cradle.gearcutterrela=[cradle.gearcutterrela;gearanglei,cradle.cutteranglei];
end


% initial force
F.tc=[];
F.fc=[];
F.rc=[];
% initial ucg
s.aft=[];
s.bef=[];

% plot
n = length(cradle.gearcutterrela); % 6 个点
hue_values = linspace(0, 1, n); % 绿色 (1/3) -> 紫色 (5/6) 在 HSV 颜色空间
colors = hsv2rgb([hue_values(:), ones(n,1), ones(n,1)]); % 转换到 RGB
% figure(15)
% hold on;
% surf(cutter.X,cutter.Y,cutter.Z,'FaceColor','b','facealpha','0.5');

%% begain to rolling
% for i = 2:length(cradle.gearcutterrela)
% for i = 1:5
for iroll=2:length(cradle.gearcutterrela)
% iroll=2;
    % rolling
    [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,rad2deg(cradle.gearcutterrela(iroll,1)));
    
    % edge at (i-1)th position
    [n,m]=size(cutter.X);
    % edge size n*3m;
    edge_ori=[reshape(cutter.X,[],1),reshape(cutter.Y,[],1),reshape(cutter.Z,[],1)];
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint,rad2deg(cradle.gearcutterrela(iroll,2)), ...
                                            cradle.vector);
    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
            rad2deg(cradle.gearcutterrela(iroll,2)),cradle.vector);  
    

    % interect process
    % revser for check
    [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,-1*rad2deg(machineset.machinerootangle));
    [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,-1*rad2deg(machineset.machinerootangle));
    
    % check from the x axis, smaller x replaced
    Xi=griddata(reshape(cutter.Y,[],1),reshape(cutter.Z,[],1),reshape(cutter.X,[],1),...
                gear.Y,gear.Z);
    index=find(gear.X>Xi);
    gear.NewX=gear.X;
    gear.NewX(index)=Xi(index);

%     %% Draw chip 
%     XW_bef=gear.X;XW_aft=gear.NewX;
% %     nochip_index_x=find(abs(XW_bef-XW_aft)<5*10^(-4)); %% non UCG area 
%     nochip_index_x=find(abs(XW_bef-XW_aft)<5*10^(-4)); %% non UCG area 
%     XW_bef(nochip_index_x) = nan; 
%     XW_aft(nochip_index_x) = nan;
%     DX=abs(XW_bef-XW_aft);% the difference between ith roll and (i-1)th roll
%     % DX=pdist2(XW_bef,XW_aft,'euclidean','Smallest',1);% the difference between ith roll and (i-1)th roll
% %     chip_x=[chip_x;DX];
% 
% 
    gear.X=gear.NewX;
%     gear.aY=gear.Y;gear.bY=gear.Y;gear.cY=gear.Y;
%     gear.aZ=gear.Z;gear.bZ=gear.Z;gear.cZ=gear.Z;
  
    % revser back
    [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.machinerootangle));
    [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,rad2deg(machineset.machinerootangle));
    % [XW_aft,gear.aY,gear.aZ]=mroty(XW_aft,gear.aY,gear.aZ,rad2deg(machineset.machinerootangle));
    % [XW_bef,gear.cY,gear.cZ]=mroty(XW_bef,gear.cY,gear.cZ,rad2deg(machineset.machinerootangle));
    % [DX,gear.bY,gear.bZ]=mroty(DX,gear.bY,gear.bZ,rad2deg(machineset.machinerootangle));
    gear.Z(gear.Z<gearzmin)=NaN;
    
% %%  draw fix the cut position 
%      % reverse gear back  
%      [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,-rad2deg(cradle.gearcutterrela(iroll,1)));
%      [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
%      [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
%      [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
%      [cutter.X,cutter.Y,cutter.Z]=mrotz(cutter.X,cutter.Y,cutter.Z,-rad2deg(cradle.gearcutterrela(iroll,1)));
%      [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotz(cutter_center(1),...
%          cutter_center(2),cutter_center(3),-rad2deg(cradle.gearcutterrela(iroll,1)));  
% 
%      % edge at ith position
%     edge_move=[reshape(cutter.X,[],1),reshape(cutter.Y,[],1),reshape(cutter.Z,[],1)];
%      %% cutting direction, try to calculate the instaneous rake
%      % roll direction
%      roll.displacement=edge_move-edge_ori;
%      roll.dir=normr(roll.displacement);
%      % roll speed
%      roll.velocity=roll.displacement/0.1;% mm/s
%      % function to define tangent vector to cutter periphery, edge.diameter
%      [edge.inivelocitydir,edge.diameter]=tangent_periphery(edge_move,cutter_center,cutter_axis_vector);% pointsnum*3
%      edge.realvelocitydir=normr(edge.inivelocitydir*cutterq.rotatespeed+roll.dir.*roll.velocity);
%      % normal vector of the edge, ~(s,u)
%      edge.move3=reshape(edge_move,n,m,3);
%      edge.normal=zeros(n,m,3);
%      for ix=1:n
%              v1=squeeze(edge.move3(ix,round(m/2),:)-edge.move3(ix,1,:));
%              v2=squeeze(edge.move3(ix,end,:)-edge.move3(ix,1,:));
%              edgen=normr(cross(v1/norm(v1),v2/norm(v2))')';
%              edge.normal(ix,:,:)=repmat(reshape(edgen,[1,1,3]),[1,m,1]);
%      end
% 
%      % surf(edge.move3(:,:,1),edge.move3(:,:,2),edge.move3(:,:,3),'facecolor','g','facealpha',0.5);
%      % axis equal
% 
% 
% %      % plot cutter, row index = edge index
% %      surf(cutter.X,cutter.Y,cutter.Z,'facecolor','g','facealpha',0.5);
% % %     plot3(cutter.X(25,:),cutter.Y(25,:),cutter.Z(25,:),'Color',colors(i,:))
% % %     surf(cutter.X,cutter.Y,cutter.Z,'facecolor','none','edgecolor',colors(i,:));
% %     plot3(edge_move(:,1),edge_move(:,2),edge_move(:,3),'b.');
% %     quiver3(edge_move(:,1),edge_move(:,2),edge_move(:,3),...
% %         edge.realvelocitydir(:,1),edge.realvelocitydir(:,2),edge.realvelocitydir(:,3),'r')
% 
% 
% 
% 
%      % 清零，只算这次的
%      s.aft=[];
%      s.bef=[];
% 
%     %  % reduced gear, gear flank
%     % [ng,mg]=size(gear.X);% 318x7126
%     % regear.X=gear.X(:,round(mg/2-mg/8):round(mg/2+mg/8));
%     % regear.Y=gear.Y(:,round(mg/2-mg/8):round(mg/2+mg/8));
%     % regear.Z=gear.Z(:,round(mg/2-mg/8):round(mg/2+mg/8));% reduce 1/4 matrix size
%     % [regear.Xr,regear.Yr,regear.Zr]=extract_machined_shape(regear);
% 
%     % regear.Xr(isinf(regear.Xr) | isnan(regear.Xr)) = [];regear.Xr=regear.Xr';
%     % regear.Yr(isinf(regear.Yr) | isnan(regear.Yr)) = [];regear.Yr=regear.Yr';
%     % regear.Zr(isinf(regear.Zr) | isnan(regear.Zr)) = [];regear.Zr=regear.Zr';
% 
%     %  %% force and ucg
%     %  [F,s,edge]=cal_chip_profile_incline(XW_aft,XW_bef,gear,cutter,edge,machineset,F,s);
%     % 
%     %  % s_thickn=s.bef-s.aft;% unsolve
%     % %% visualization of ucg and force
%     %  % plot ucg
%     %  figure('Name','ucg')
%     %  hold on
%     %  surf(s.bef(:,:,1),s.bef(:,:,2),s.bef(:,:,3));
%     %  surf(s.aft(:,:,1),s.aft(:,:,2),s.aft(:,:,3));
%     %  axis equal
%     % 
%     % 
%     % 
%     % 
%     %  % plot force
%     %  figure('Name','force plot')
%     %  plot(F.tc);hold on;
%     %  plot(F.fc);
%     %  plot(F.rc);hold off
% 
%      % % tool-chip interface
%      % % [edge]=cal_tool_chip_interface(edge,s,i);
%      % % san, tu, t, one moment of s
%      % cal_tool_chip_interface;
% 
% 
% 
% 
% 
%     % % plot to see the overview
%     % figure(2)
%     % % surf(gear.X,gear.Y,gear.Z);shading interp;
%     % surf(regear.X,regear.Y,regear.Z);shading interp;axis equal
%     % % plot3(regear.X,regear.Y,regear.Z,'g.')
%     % 
%     % hold on;
%     % plot3(edge.intersect(:,:,1),edge.intersect(:,:,2),edge.intersect(:,:,3),'k.')
%     % plot3(s.aft(:,:,1),s.aft(:,:,2),s.aft(:,:,3),'r.')
%     % plot3(s.bef(:,:,1),s.bef(:,:,2),s.bef(:,:,3),'b.')
%     % axis equal
%     % view([90,45])
%     % legend('Gear flank','Cutting edge','nth pass cut','(n-1)th pass cut')
%     % 
%     % % % temperature
%     % % cal_worktemp(s,gear);% s=ucg=heat source, gear=3d surface space
% 
    
    % % draw for confirm, cutter movement, ucg
    % figure(2);cla
    % % surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','r','FaceAlpha',0.5);
    % hold on
    % surf(gear.X,gear.Y,gear.Z,'edgecolor','none');shading interp
    % % surf(cutter.X(1:end/2,:),cutter.Y(1:end/2,:),cutter.Z(1:end/2,:),'facecolor','b','facealpha',0.2,'edgecolor','none')
    % % surf(cutter.X(end/2+1:end,:),cutter.Y(end/2+1:end,:),cutter.Z(end/2+1:end,:),'facecolor','b','facealpha',0.2,'edgecolor','none')
    % 
    % %% plot ucg
    % % C=DX;% chip thickness
    % % surf(XW_aft,gear.aY,gear.aZ,C);shading interp
    % % caxis([0 max(max(C))])
    % % colormap jet;colorbar
    % % plot3(cradle.centerpoint(1),cradle.centerpoint(2),cradle.centerpoint(3),'or','displayname','Cradle center');
    % % legend('Cutting tool','Work gear','Cradle center')
    % xlabel('x [mm]');ylabel('y [mm]');zlabel('z [mm]');
    % view([90 45]);
    % axis equal;
    % hold off;
    % pause(.5)

     % % return to gear cut position  
     % [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,rad2deg(cradle.gearcutterrela(iroll,1)));
     % [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,rad2deg(cradle.gearcutterrela(iroll,1)));
     % [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,rad2deg(cradle.gearcutterrela(iroll,1)));
     % [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,rad2deg(cradle.gearcutterrela(iroll,1)));
     % [cutter.X,cutter.Y,cutter.Z]=mrotz(cutter.X,cutter.Y,cutter.Z,rad2deg(cradle.gearcutterrela(iroll,1)));
     % [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotz(cutter_center(1),...
     %     cutter_center(2),cutter_center(3),rad2deg(cradle.gearcutterrela(iroll,1)));  


     % reverse cutter back (disable to see finished position)     
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint, ...
                                            -1*rad2deg(cradle.gearcutterrela(iroll,2)), ...
                                            cradle.vector);

    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
        -rad2deg(cradle.gearcutterrela(iroll,2)),cradle.vector);

     % reverse gear back  (disable to see finished position)
     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,-rad2deg(cradle.gearcutterrela(iroll,1)));
     % [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     % [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     % [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,-rad2deg(cradle.gearcutterrela(iroll,1))); 


     %
     % XW_aft(isinf(XW_aft) | isnan(XW_aft)) = [];
     % DX(isinf(DX) | isnan(DX)) = [];
         % draw for confirm, cutter movement, ucg

end
    
    % surf(cutter.X,cutter.Y,cutter.Z,'EdgeColor','none','FaceColor','r','FaceAlpha',0.5);
    hold on
    contour3(gear.X,gear.Y,gear.Z,20,'k');
    % surf(cutter.X(1:end/2,:),cutter.Y(1:end/2,:),cutter.Z(1:end/2,:),'facecolor','b','facealpha',0.2,'edgecolor','none')
    % surf(cutter.X(end/2+1:end,:),cutter.Y(end/2+1:end,:),cutter.Z(end/2+1:end,:),'facecolor','b','facealpha',0.2,'edgecolor','none')

    %% plot ucg
    % C=DX;% chip thickness
    % surf(XW_aft,gear.aY,gear.aZ,C);shading interp
    % caxis([0 max(max(C))])
    % colormap jet;colorbar
    % plot3(cradle.centerpoint(1),cradle.centerpoint(2),cradle.centerpoint(3),'or','displayname','Cradle center');
    % legend('Cutting tool','Work gear','Cradle center')
    xlabel('x [mm]');ylabel('y [mm]');zlabel('z [mm]');
    view([90 45]);
    axis equal;
    % hold off;
    pause(.5)


    % % 应力分布
    % % normal stress
    % figure(12)
    % surf(sqrt((cP(:,3*(1:Ntt)-2)).^2+(cP(:,3*(1:Ntt)-1)).^2), cP(:,3*(1:Ntt)),Pn);hold on;
    % plot(sqrt(cs(:,1).^2+cs(:,2).^2),cs(:,3),'k-');hold off
    % shading interp;axis equal;view(2);box on;
    % hcb = colorbar;
    % % clbar=get(hcb,'Limits');
    % % set(hcb,'Ticks',[round(linspace(clbar(1),clbar(2),10))]);
    % % hcb.Limits=[600,2500];
    % hcb.Title.String='Unit (Mpa)';
    % title('Normal stress at the rake face')
    % % shear stress
    % figure(13)
    % surf(sqrt((cP(:,3*(1:Ntt)-2)).^2+(cP(:,3*(1:Ntt)-1)).^2), cP(:,3*(1:Ntt)),taun);hold on;
    % plot(sqrt(ctc_sec(:,m/3-3).^2+ctc_sec(:,m/3-2).^2),ctc_sec(:,m/3-1),'k-');hold off
    % shading interp;axis equal;view(2);box on;
    % hcb = colorbar;
    % hcb.Title.String='Unit (Mpa)';
    % title('Shear stress at the rake face')
    % % friction heat flux
    % figure(14)
    % surf(sqrt((cP(:,3*(1:Ntt)-2)).^2+(cP(:,3*(1:Ntt)-1)).^2), cP(:,3*(1:Ntt)),qf);hold on;
    % plot(sqrt(ctc_sec(:,m/3-3).^2+ctc_sec(:,m/3-2).^2),ctc_sec(:,m/3-1),'k-');hold off
    % shading interp;axis equal;view(2);box on;
    % hcb = colorbar;
    % hcb.Title.String='Unit (W/mm2)';
    % title('Frictional heat flux at the rake face')


 
    
%     % revser cutter to flat, block if not necessary
%     [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,-90-rad2deg(machineset.machinerootangle));
%     [cutter_center(1),cutter_center(2),cutter_center(3)]=mroty(cutter_center(1),cutter_center(2),cutter_center(3),-90-rad2deg(machineset.machinerootangle));
%     [XW_aft,gear.aY,gear.aZ]=mroty(XW_aft,gear.aY,gear.aZ,-90-rad2deg(machineset.machinerootangle));
%     % bef
%     [XW_bef,gear.cY,gear.cZ]=mroty(XW_bef,gear.cY,gear.cZ,-90-rad2deg(machineset.machinerootangle));
% %     [DX,gear.bY,gear.bZ]=mroty(DX,gear.bY,gear.bZ,-90-rad2deg(machineset.machinerootangle));

% % plot ucg  
%     if i==6
%     figure(6)
% %     contour3(cutter.X,cutter.Y,cutter.Z,20); hold on
% %     plot3(cutter_center(1),cutter_center(2),cutter_center(3),'or')
%     surf(XW_aft,gear.aY,gear.aZ);
%     hold on
%     surf(XW_bef,gear.cY,gear.cZ);
%     axis equal;view(90,50);grid on
%     xlabel('x'),ylabel('y');zlabel('z');hold off% figure(3);
%     end

% end   
% [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,sum(-rad2deg(cradle.gearcutterrela(1:i,1))));
% [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,-sum(rad2deg(cradle.gearcutterrela(1:i,1))));
% [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,-sum(rad2deg(cradle.gearcutterrela(1:i,1))));
% 
% 
% % surf(gear.X,gear.Y,gear.Z,'facecolor',[0.5,0.5,0.5]);
% % contour3(gear.X,gear.Y,gear.Z,20,'k')
% % surf(XW_aft,gear.aY,gear.aZ,'facecolor','b')
% %% plot ucg
% C=DX;% chip thickness
% surf(XW_aft,gear.aY,gear.aZ,C);shading interp
% caxis([0 max(max(C))])
% colormap jet;colorbar
% % plot3(cradle.centerpoint(1),cradle.centerpoint(2),cradle.centerpoint(3),'or','displayname','Cradle center');
% % legend('Cutting tool','Work gear','Cradle center')
% xlabel('x [mm]');ylabel('y [mm]');zlabel('z [mm]');
% % zlim([-25,32])
% % xlim([0,65])
% % xlim([10,40])
% grid on
% set(gca,'XMinorTick','on')
% grid minor
% % legend('Tool surface','Tool points','Cutting direction','Gear flank','Remove region')
% % view(160,30)
% view(90,45)
% axis equal