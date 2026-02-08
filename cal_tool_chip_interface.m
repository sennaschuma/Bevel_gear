function [edge]=cal_tool_chip_interface(edge,s,im)
% save one roll as a video

% tool-chip contact video
FileDir = fullfile(pwd,'cutting_chip','contact_area');
videoname=sprintf('%s-%d',FileDir,im);
v=VideoWriter(videoname,'Motion JPEG AVI');
v.FrameRate = 2;
open(v);

% % temperature video
% FileDir = fullfile(pwd,'cutting_chip','worktemp');
% videoname=sprintf('%s-%d',FileDir,iroll);
% v=VideoWriter(videoname,'Motion JPEG AVI');
% v.FrameRate = 2;
% open(v);

% inner blade
for ii=1:size(edge.intersectin,1)
    % i=round(size(edge.intersect,1)/2);
    % ii=50; % timepoint
    sb=squeeze([s.befin(:,ii,:)]);
    sa=squeeze([s.aftin(:,ii,:)]);

    sax=sa(:,1);say=sa(:,2);saz=sa(:,3);sbx=sb(:,1);sby=sb(:,2);sbz=sb(:,3);
    sax(isinf(sax) | isnan(sax)) = [];sbx(isinf(sbx) | isnan(sbx)) = [];
    say(isinf(say) | isnan(say)) = [];sby(isinf(sby) | isnan(sby)) = [];
    saz(isinf(saz) | isnan(saz)) = [];sbz(isinf(sbz) | isnan(sbz)) = [];
    san=[sax,say,saz];sbn=[sbx,sby,sbz];
    san=sortrows(san,2); % sort by y axis, make sure the normal vector having the same direction
    sbn=sortrows(sbn,2);

    % figure
    % hold on
    % plot3(sbn(:,1),sbn(:,2),sbn(:,3),'b-');
    % plot3(san(:,1),san(:,2),san(:,3),'r-');
    % axis equal

    [tu_in,~]=pdist2(sbn,san,'euclidean','smallest',1);
    Nt=size(tu_in,2); % number of contact length

    % %% finite element of contact length
    % rese=1e-3;% resolution of contact length
    % Ntt=round(round(max(tu),3)/rese);% number of elements on single contact length
    % t=nan(Nt,Ntt);
    % 
    % [~,N_vec]=tangent_normal_vector2(san);
    % 
    % for i=1:Nt % point num
    %     ti=rese:rese:tu(i);% resolution of tu
    %     for j=1:length(ti) % point num on each contact length
    %         t(i,j)=ti(j);
    %     end
    % end
    % cP=nan(Nt,Ntt,3); 
    % % cP, points in the contact area, vectorized
    % for i=1:Nt % row 
    %     for j=1:Ntt
    % %         cP(i,3*j-2:3*j)=T_vec(i,:)+t(i,j)*N_vec(i,:);
    %         cP(i,j,:)=san(i,:)+t(i,j)*N_vec(i,:);
    %     end
    % end
    % % 刀具-ucg接触面积

    R=rotatePlane(squeeze(edge.normalin(ii,1,:)),[0,0,1]);
    % rotate
    sanv_in=(R*san')';sbnv_in=(R*sbn')';
    % cutting edge
    edgesec=squeeze(edge.intersectin(ii,:,:));
    % [edgesec(:,1),edgesec(:,2),edgesec(:,3)]=mrotvector(edgesec(:,1),edgesec(:,2),edgesec(:,3),theta,axisvec);
    edgesec_in=(R*edgesec')';
    % edge length
    edge.deltain=diff(edgesec_in,1,1);

    edge.segment_lengthin=sqrt(sum(edge.deltain.^2,2));

    edge.cum_distancein=[0;cumsum(edge.segment_lengthin)];

    % create split line at the tool
    [P2,midvec]=verticalline(edgesec_in(1,:),edgesec_in(end-5,:),edgesec_in(end,:));


    midvec

    % rotation matrix of the axes
    % convex
    % theta=acos(dot(midvec,[1,0,0])/norm(midvec));
    % concave
    theta=-acos(dot(midvec,[1,0,0])/norm(midvec));

    Rv=[cos(theta),-sin(theta),0;sin(theta),cos(theta),0;0,0,1];
    edgesec_in=(Rv*edgesec_in')';sanv_in=(Rv*sanv_in')';sbnv_in=(Rv*sbnv_in')';P2=(Rv*P2')';
    P3=edgesec_in(1,:);


    % plot
    FigH=figure;
    % axis tight manual % ensure axis limits do not auto-scale each frame
    plot3(edgesec_in(:,1),edgesec_in(:,2),edgesec_in(:,3),'k-');
    hold on
    for i = 1:(size(edgesec_in,1)-1)
    % Upper triangle (P2, P1(i), P1(i+1))
    fill3([P2(1), edgesec_in(i,1), edgesec_in(i+1,1)], ...
          [P2(2), edgesec_in(i,2), edgesec_in(i+1,2)], ...
          [P2(3), edgesec_in(i,3), edgesec_in(i+1,3)], ...
          [0.7 0.7 0.7],  'EdgeColor', 'none');

    % Lower triangle (P3, P1(i+1), P1(i))
    fill3([P3(1), edgesec_in(i+1,1), edgesec_in(i,1)], ...
          [P3(2), edgesec_in(i+1,2), edgesec_in(i,2)], ...
          [P3(3), edgesec_in(i+1,3), edgesec_in(i,3)], ...
          [0.7 0.7 0.7],  'EdgeColor', 'none');
    end
    plot3(sanv_in(:,1),sanv_in(:,2),sanv_in(:,3),'r.')% 3的倍数
    plot3(sbnv_in(:,1),sbnv_in(:,2),sbnv_in(:,3),'b.') 
    % % contact area shown by fill the area between two curves
    % for i = 1:min(size(sanv_out,1),size(sbnv_out,1)) - 1
    % % Create a quadrilateral connecting two points from each curve
    % fill3( ...
    %     [sbnv_out(i, 1), sbnv_out(i+1, 1), sanv_out(i+1, 1), sanv_out(i, 1)], ...
    %     [sbnv_out(i, 2), sbnv_out(i+1, 2), sanv_out(i+1, 2), sanv_out(i, 2)], ...
    %     [sbnv_out(i, 3), sbnv_out(i+1, 3), sanv_out(i+1, 3), sanv_out(i, 3)], ...
    %     'm',  'EdgeColor', 'none');% transparency, add FaceAlpha
    % end
    hold off
    % xlabel('X');
    % ylabel('Y');
    % zlabel('Z');
    % legend('cutting edge','nth pass cut','(n-1)th pass cut','location','northeast')
    % viewvec=squeeze(edge.normalin(ii,1,:));
    % view(viewvec)
    view([0,0,-1])
    % view([90,90])
    % axis equal
    axis tight manual
    axis equal
    axis off
    % xlim([15,25])
    % grid minor
    % grid on
    set(gca,'xticklabel',[],'yticklabel',[],'fontsize',12);

    % savefig
    FilePre = sprintf('%s-%d-%d', 'contactarea-in', im, ii);
    % savefig(FigH, fullfile(FileDir, [FilePre '.fig']))
    print(FigH, fullfile(FileDir, [FilePre '.png']), '-r300', '-dpng')
    img=imread(fullfile(FileDir, [FilePre '.png']));
    % saveas(FigH,fullfile(FileDir, [FilePre '.png']),'resolution',300)
    % frame=getframe(FigH);
    writeVideo(v,img)
end
    % outer blade
for ii=1:size(edge.intersectout,1)
    % ii=50; % timepoint
    sb=squeeze([s.befout(:,ii,:)]);
    sa=squeeze([s.aftout(:,ii,:)]);
    
    sax=sa(:,1);say=sa(:,2);saz=sa(:,3);sbx=sb(:,1);sby=sb(:,2);sbz=sb(:,3);
    sax(isinf(sax) | isnan(sax)) = [];sbx(isinf(sbx) | isnan(sbx)) = [];
    say(isinf(say) | isnan(say)) = [];sby(isinf(sby) | isnan(sby)) = [];
    saz(isinf(saz) | isnan(saz)) = [];sbz(isinf(sbz) | isnan(sbz)) = [];
    san=[sax,say,saz];sbn=[sbx,sby,sbz];
    san=sortrows(san,2); % sort by y axis, make sure the normal vector having the same direction
    sbn=sortrows(sbn,2);


    [tu_out,~]=pdist2(sbn,san,'euclidean','smallest',1);
    Nt=size(tu_out,2); % number of contact length
    
    % %% finite element of contact length
    % rese=1e-3;% resolution of contact length
    % Ntt=round(round(max(tu.out),3)/rese);% number of elements on single contact length
    % t=nan(Nt,Ntt);
    % 
    % [~,N_vec]=tangent_normal_vector2(san);
    % 
    % for i=1:Nt % point num
    %     ti=rese:rese:tu(i);% resolution of tu
    %     for j=1:length(ti) % point num on each contact length
    %         t(i,j)=ti(j);
    %     end
    % end
    % cP=nan(Nt,Ntt,3); 
    % % cP, points in the contact area, vectorized
    % for i=1:Nt % row 
    %     for j=1:Ntt
    % %         cP(i,3*j-2:3*j)=T_vec(i,:)+t(i,j)*N_vec(i,:);
    %         cP(i,j,:)=san(i,:)+t(i,j)*N_vec(i,:);
    %     end
    % end
    % 刀具-ucg接触面积

    R=rotatePlane(squeeze(edge.normalout(ii,1,:)),[0,0,1]);
    % rotate
    sanv_out=(R*san')';sbnv_out=(R*sbn')';
    % cutting edge
    edgesec=squeeze(edge.intersectout(ii,:,:));
    % [edgesec(:,1),edgesec(:,2),edgesec(:,3)]=mrotvector(edgesec(:,1),edgesec(:,2),edgesec(:,3),theta,axisvec);
    edgesec_out=(R*edgesec')';
    edge.deltaout=diff(edgesec_out,1,1);
    edge.segment_lengthout=sqrt(sum(edge.deltaout.^2,2));
    edge.cum_distanceout=[0;cumsum(edge.segment_lengthout)];
    % create split line at the tool
    [P2,midvec]=verticalline(edgesec_out(end,:),edgesec_out(5,:),edgesec_out(1,:));

    % rotation matrix
    % convex
    % theta=acos(dot(midvec,[1,0,0])/norm(midvec));
    % concave
    theta=-acos(dot(midvec,[1,0,0])/norm(midvec));
    Rv=[cos(theta),-sin(theta),0;sin(theta),cos(theta),0;0,0,1];
    edgesec_out=(Rv*edgesec_out')';sanv_out=(Rv*sanv_out')';sbnv_out=(Rv*sbnv_out')';P2=(Rv*P2')';
    P3=edgesec_out(1,:);

    topb=[linspace(edgesec_out(1,1),edgesec_out(end,1),size(edgesec_out,1))',linspace(edgesec_out(1,2),edgesec_out(end,2),size(edgesec_out,1))',...
        linspace(edgesec_out(1,3),edgesec_out(end,3),size(edgesec_out,1))'];
    % plot tool chip interface 
    FigH=figure;
    % axis tight manual % ensure axis limits do not auto-scale each frame
    plot3(edgesec_out(:,1),edgesec_out(:,2),edgesec_out(:,3),'k-');
    hold on


    % plot3(topb(:,1),topb(:,2),topb(:,3),'k.')
    % for i = 1:size(edgesec_out,1) - 1
    % % Create a quadrilateral connecting two points from each curve
    % fill3( ...
    %     [edgesec_out(i, 1), edgesec_out(i+1, 1), topb(i+1,1), topb(i,1)], ...
    %     [edgesec_out(i, 2), edgesec_out(i+1, 2), topb(i+1,2), topb(i,2)], ...
    %     [edgesec_out(i, 3), edgesec_out(i+1, 3), topb(i+1,3), topb(i,3)], ...
    %       [0.7 0.7 0.7],  'EdgeColor', 'none');
    % end
    for i = 1:(size(edgesec_out,1)-1)
    % Upper triangle (P2, P1(i), P1(i+1))
    fill3([P2(1), edgesec_out(i,1), edgesec_out(i+1,1)], ...
          [P2(2), edgesec_out(i,2), edgesec_out(i+1,2)], ...
          [P2(3), edgesec_out(i,3), edgesec_out(i+1,3)], ...
          [0.7 0.7 0.7],  'EdgeColor', 'none');
    
    % Lower triangle (P3, P1(i+1), P1(i))
    fill3([P3(1), edgesec_out(i+1,1), edgesec_out(i,1)], ...
          [P3(2), edgesec_out(i+1,2), edgesec_out(i,2)], ...
          [P3(3), edgesec_out(i+1,3), edgesec_out(i,3)], ...
          [0.7 0.7 0.7],  'EdgeColor', 'none');
    end
    plot3(sanv_out(:,1),sanv_out(:,2),sanv_out(:,3),'r.')% 3的倍数
    plot3(sbnv_out(:,1),sbnv_out(:,2),sbnv_out(:,3),'b.') 
    % % contact area shown by fill the area between two curves
    % for i = 1:min(size(sanv_out,1),size(sbnv_out,1)) - 1
    % % Create a quadrilateral connecting two points from each curve
    % fill3( ...
    %     [sbnv_out(i, 1), sbnv_out(i+1, 1), sanv_out(i+1, 1), sanv_out(i, 1)], ...
    %     [sbnv_out(i, 2), sbnv_out(i+1, 2), sanv_out(i+1, 2), sanv_out(i, 2)], ...
    %     [sbnv_out(i, 3), sbnv_out(i+1, 3), sanv_out(i+1, 3), sanv_out(i, 3)], ...
    %     'm',  'EdgeColor', 'none');% transparency, add FaceAlpha
    % end
    hold off
    % xlabel('X');
    % ylabel('Y');
    % zlabel('Z');
    % legend('cutting edge','nth pass cut','(n-1)th pass cut','location','northeast')
    % viewvec=squeeze(edge.normalout(ii,1,:));
    % view(viewvec)
    view([0,0,-1])
    % view([90,90])
    % view()
    % axis equal
    axis tight manual
    axis equal
    axis off
    % xlim([15,25])
    % grid minor
    % grid on
    set(gca,'xticklabel',[],'yticklabel',[],'fontsize',12);

    % savefig
    FilePre = sprintf('%s-%d-%d', 'contactarea-out', im, ii);
    % savefig(FigH, fullfile(FileDir, [FilePre '.fig']))
    print(FigH, fullfile(FileDir, [FilePre '.png']), '-r300', '-dpng')
    img=imread(fullfile(FileDir, [FilePre '.png']));
    % saveas(FigH,fullfile(FileDir, [FilePre '.png']),'resolution',300)
    % frame=getframe(FigH);
    writeVideo(v,img)

end
    % %% chip thickness along edge, sanv,sbnv,edgesec,tu
    % distances1=sqrt(sum((edgesec_in-sanv_in(1,:)).^2,2));
    % distances2=sqrt(sum((edgesec_in-sanv_in(end,:)).^2,2));
    % distances3=sqrt(sum((edgesec_out-sbnv_out(1,:)).^2,2));
    % distances4=sqrt(sum((edgesec_out-sbnv_out(end,:)).^2,2));
    % [~,closestidx1]=min(distances1);
    % [~,closestidx2]=min(distances2);
    % [~,closestidx3]=min(distances3);
    % [~,closestidx4]=min(distances4);
    % % cumulative edge length
    % edge.deltain=diff(edgesec_in,1,1);
    % edge.deltaout=diff(edgesec_out,1,1);
    % edge.segment_length=[sqrt(sum(edge.deltain.^2,2));sqrt(sum(edge.deltaout.^2,2))];
    % edge.cum_distance=[0;cumsum(edge.segment_length)];
    % % allocate chip thickness
    % stepin=round(length(tu_in)/(closestidx1-closestidx2));
    % stepout=round(length(tu_out)/(closestidx3-closestidx4));
    % tu_in_new=tu_in(1,1:stepin:end);
    % tu_out_new=tu_out(1,1:stepout:end);

    % size(tu_total)
    % 
    % size(sbnv_in)
    % size(sanv_in)
    % size(edgesec_in)
    % size(tu_in)

    % figure
    % hold on
    % plot(edge.cum_distance(closestidx2-1:closestidx1),tu_in_new','b-');
    % plot(edge.cum_distance(closestidx4:closestidx3),tu_out_new','r-');
    % legend('inner blade','outer blade');
    % pbaspect([1,1.2,1])
    % xlabel('Cumulative distance along edge (mm)')
    % ylabel('UCG thickness (mm)')
    % set(gca,'fontsize',14);
    % xlim([0 edge.cum_distance(end)])
    % size(edge.cum_distance(closestidx4-1:closestidx3))
    



    % figure
    % hold on
    % plot(edge.cum_distancein,tu_totalin,'b-');
    % plot(edge.cum_distanceout,tu_totalout,'r-')
    % xlabel('Point distance along cutting edge (mm)')
    % ylabel('Chip thickness (mm)')
    % pbaspect([3,1,1])
    % hold off






    %  %% temperature
    % %% cutting force coefficient
    % para_cutting_model;
    % 
    % %% A type of cutting forces, focus on cutter rake face, wear and temperature model,Ozlu,et.al
    % % force constants is a global value,while stress is locally different,though they have the same unit,N/mm2
    % % tool-chip contact length
    % clc=tu'/cut.chipratio;
    % % sticking zone length
    % clp=clc*(-(cut.shearstressexit/(cut.normalstresstip*cut.frictioncoefficient))^(1/3)+1);
    % % normal stress
    % Pn=cut.normalstresstip*(1-t./(clc)).^3;
    % % shear stress at sticking zone
    % tau1=cut.shearstressexit;
    % % shear stress at sliding zone
    % taun=cut.frictioncoefficient*cut.normalstresstip*(1-t./clc).^3;
    % % shear stress at rubbing zone
    % taur=1;
    % 
    % % velocity at chip
    % % function to define tangent vector to cutter periphery, 
    % cPr=reshape(cP,[],3);[nc,mc,~]=size(cP);
    % [~,chip.diameter]=tangent_periphery(cPr,cutter_center,cutter_axis_vector);% pointsnum*3
    % chip.diameter=reshape(chip.diameter,nc,mc);
    % cut.chipvelocity=cutterq.rotatespeed/60*chip.diameter*pi; %mm/s
    % % % velocity at all edge
    % % cut.velocity=cutterq.rotatespeed/60*edge.diameter*pi; %mm/s
    % 
    % 
    % % heat flux
    % % chip flow velocity
    % cut.chipflowvelocity=cut.chipvelocity*sin(cut.efficientrakeangle)/cos(cut.shearangle-cut.efficientrakeangle);
    % % shear velocity
    % cut.shearvelocity=cut.chipvelocity*cos(cut.efficientrakeangle)/cos(cut.shearangle-cut.efficientrakeangle);
    % size(cut.chipflowvelocity)
    % size(cut.shearvelocity)
    % % frictional heat flux, W/mm2=N/mm2*m/s
    % qf=taun.*cut.chipflowvelocity*10^-3;
    % % shear heat flux, W/mm2=N/mm2*m/s
    % qs=tau1.*cut.shearvelocity*10^-3;
    % % rubbing heat flux
    % qr=taur.*cut.chipvelocity;
% 
% 
%     % % calculate work temperature
%     % temp_thistime=cal_worktemp(san,regear,tu,cut,qs);
%     % 
%     % % plot work temperature
%     % FigH=figure;
%     % surf(regear.X,regear.Y,regear.Z,'FaceColor',[0.5,0.5,0.5],'EdgeColor','none')
%     % colormap jet
%     % colorbar
%     % hold on
%     % surf(regear.Xr,regear.Yr,regear.Zr,temp_thistime,'EdgeColor','none');
%     % axis equal;hold off
%     % grid minor
%     % view(90,45)
%     % xlabel('X');
%     % ylabel('Y');
%     % zlabel('Z');
%     % legend('Gear flank','Cutting region','location','south')
%     % % axis tight manual
%     % axis equal
%     % set(gca,'xticklabel',[],'yticklabel',[],'fontsize',12);
%     % % savefig
%     % FilePre = sprintf('%s-%d-%d', 'worktemp', iroll, ii);
%     % print(FigH, fullfile(FileDir, [FilePre '.png']), '-r300', '-dpng')
%     % img=imread(fullfile(FileDir, [FilePre '.png']));
%     % writeVideo(v,img)
% 
% 

    close(v);
    disp(['Video saved as ', videoname]);
end
