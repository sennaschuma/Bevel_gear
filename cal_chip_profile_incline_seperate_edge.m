% function [F,s,dA,edge,M_nan,Hv_total]=cal_chip_profile_incline_seperate_edge(XW_aft,XW_bef,indexin,indexout,gear,cutter,edge,machineset,simu,F,dA)
%% this file is used to project the ucg on the tool surface
% initial force
F.tcin=[];
F.fcin=[];
F.rcin=[];
F.tcout=[];F.fcout=[];F.rcout=[];
% initial ucg
s.aftin=[];s.aftout=[];s.befout=[];
s.befin=[];
% initial angle
edge.rakeanglein=[];
edge.rakeangleout=[];
% initial area
dA.int=[];dA.outt=[];
% initial hardness
Hv.in=[];Hv.out=[];

%% 定位工件切削区域
% aft
% X
old2newIndex = zeros(size(reshape(XW_aft,1,[])));
mask=~isnan(reshape(XW_aft,1,[]));
XW_aft=XW_aft(mask);
% lookup for old index
old2newIndex(mask) = 1 : sum(mask);
% 4) Convert old indices to new indices
indexin_new = old2newIndex(indexin);indexout_new = old2newIndex(indexout);
indexin_new(indexin_new==0)=[];indexout_new(indexout_new==0)=[];
XW_aftin=XW_aft(indexin_new);XW_aftout=XW_aft(indexout_new);
% Y
gear.aY(isinf(gear.aY) | isnan(gear.aY)) = [];
gear.aYin=gear.aY(indexin_new);gear.aYout=gear.aY(indexout_new);
% Z
gear.aZ(isinf(gear.aZ) | isnan(gear.aZ)) = [];
gear.aZin=gear.aZ(indexin_new);gear.aZout=gear.aZ(indexout_new);
% size(XW_aftin)
% size(gear.aYin)


% bef
old2newIndexb = zeros(size(reshape(XW_bef,1,[])));
mask_bef=~isnan(reshape(XW_bef,1,[]));
XW_bef=XW_bef(mask_bef);
% lookup for old index
old2newIndexb(mask_bef) = 1 : sum(mask_bef);
% 4) Convert old indices to new indices
indexin_new = old2newIndexb(indexin);indexout_new = old2newIndexb(indexout);
indexin_new(indexin_new==0)=[];indexout_new(indexout_new==0)=[];
XW_befin=XW_bef(indexin_new);XW_befout=XW_bef(indexout_new);

gear.cY(isinf(gear.cY) | isnan(gear.cY)) = [];
gear.cZ(isinf(gear.cZ) | isnan(gear.cZ)) = [];
gear.cYin=gear.cY(indexin_new);gear.cYout=gear.cY(indexout_new);
gear.cZin=gear.cZ(indexin_new);gear.cZout=gear.cZ(indexout_new);

% generate gear mesh by ball-pivot method

pcCloudaftin=pointCloud([XW_aftin',gear.aYin',gear.aZin']);
pcCloudaftout=pointCloud([XW_aftout',gear.aYout',gear.aZout']);

pcCloudbefin=pointCloud([XW_befin',gear.cYin',gear.cZin']);
pcCloudbefout=pointCloud([XW_befout',gear.cYout',gear.cZout']);

[meshain,~]=pc2surfacemesh(pcCloudaftin,'ball-pivot');
[meshaout,~]=pc2surfacemesh(pcCloudaftout,'ball-pivot');

[meshbin,~]=pc2surfacemesh(pcCloudbefin,'ball-pivot');
[meshbout,~]=pc2surfacemesh(pcCloudbefout,'ball-pivot');
% % plot, mesh contains vertices and faces
% surfaceMeshShow(meshain);
% hold on;
% surfaceMeshShow(meshaout)
    % figure
    % hold on
    % plot3(XW_befin,gear.cYin,gear.cZin,'b.');
    % plot3(XW_befout,gear.cYout,gear.cZout,'r.');
    % surf(cutter.X,cutter.Y,cutter.Z);
    % shading interp
    % axis equal
    % view([90,45])

%% 定位参与切削的edge
% reverse for check
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,-1*rad2deg(machineset.machinerootangle));
[XW_aft,gear.aY,gear.aZ]=mroty(XW_aft,gear.aY,gear.aZ,-1*rad2deg(machineset.machinerootangle));
[XW_befin,gear.cYin,gear.cZin]=mroty(XW_befin,gear.cYin,gear.cZin,-1*rad2deg(machineset.machinerootangle));
[XW_befout,gear.cYout,gear.cZout]=mroty(XW_befout,gear.cYout,gear.cZout,-1*rad2deg(machineset.machinerootangle));
% [XW_bef,gear.cY,gear.cZ]=mroty(XW_bef,gear.cY,gear.cZ,-1*rad2deg(machineset.machinerootangle));

% interplation method
% [nc,mc]=size(cutter.X);
Xicin=griddata(reshape(gear.cYin,[],1),reshape(gear.cZin,[],1),reshape(XW_befin,[],1),...
            cutter.Y(:,1:end/2),cutter.Z(:,1:end/2));
Xicout=griddata(reshape(gear.cYout,[],1),reshape(gear.cZout,[],1),reshape(XW_befout,[],1),...
            cutter.Y(:,end/2+1:end),cutter.Z(:,end/2+1:end));
cutter.Yc=cutter.Y;cutter.Zc=cutter.Z;

% reverse back
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.machinerootangle));
[XW_aft,gear.aY,gear.aZ]=mroty(XW_aft,gear.aY,gear.aZ,rad2deg(machineset.machinerootangle));
[XW_befin,gear.cYin,gear.cZin]=mroty(XW_befin,gear.cYin,gear.cZin,rad2deg(machineset.machinerootangle));
[XW_befout,gear.cYout,gear.cZout]=mroty(XW_befout,gear.cYout,gear.cZout, rad2deg(machineset.machinerootangle));
[Xicin,cutter.Yc(:,1:end/2),cutter.Zc(:,1:end/2)]=mroty(Xicin,cutter.Yc(:,1:end/2),cutter.Zc(:,1:end/2),rad2deg(machineset.machinerootangle));
[Xicout,cutter.Yc(:,end/2+1:end),cutter.Zc(:,end/2+1:end)]=mroty(Xicout,cutter.Yc(:,end/2+1:end),cutter.Zc(:,end/2+1:end),rad2deg(machineset.machinerootangle));

% figure
% hold on
% surf(Xicin,cutter.Yc(:,1:end/2),cutter.Zc(:,1:end/2));
% surf(Xicout,cutter.Yc(:,end/2+1:end),cutter.Zc(:,end/2+1:end));
% shading interp;axis equal
% view([90,45])
% 
% 
% figure
% hold on
% surf(cutter.X,cutter.Y,cutter.Z);
% plot3(XW_befin,gear.cYin,gear.cZin,'b.');
% shading interp
% axis equal


% figure
% hold on
% surf(cutter.X(:,1:end/2),cutter.Y(:,1:end/2),cutter.Z(:,1:end/2),'EdgeColor','none','FaceColor','b');
% surf(cutter.X(:,end/2+1:end),cutter.Y(:,end/2+1:end),cutter.Z(:,end/2+1:end),'EdgeColor','none','FaceColor','r');
% axis equal

[n,m]=size(cutter.X);
mask_edgein=find(~isnan(Xicin));
mask_edgeout=find(~isnan(Xicout));
% mask_edgein_all=(floor((mask_edgein-1)/n))*n+mod(mask_edgein,n)+1;
% mask_edgeout_all=(floor((mask_edgeout-1)/n)+m/2)*n+mod(mask_edgeout,n)+1;
% mask_edgeall=[mask_edgein_all;mask_edgeout_all];
mask_edgeall=[mask_edgein;n*m/2+mask_edgeout];
% transform building direction to the cutting direction
edge.normalr=reshape(edge.normal,[],3);
edge.normalr=edge.normalr(mask_edgeall,:);
%% (alpha,beta)
% angle between cutting direction and YZ plane
dot_proj = edge.normalr(:,2).^2 + edge.normalr(:,3).^2;       % dot product A · A_proj
norm_A = sqrt(edge.normalr(:,1).^2 + edge.normalr(:,2).^2 + edge.normalr(:,3).^2);
norm_proj = sqrt(edge.normalr(:,2).^2 + edge.normalr(:,3).^2);
cos_alpha = dot_proj ./ (norm_A .* norm_proj);
alpha = acosd(cos_alpha);     % in degrees


% 2. Angle between projected vector on YZ and Z-axis (beta)
% proj vector = [0, y, z], z-axis = [0, 0, 1]
dot_z = edge.normalr(:,1);                     % dot product = z
norm_proj = sqrt(edge.normalr(:,2).^2 + edge.normalr(:,3).^2);
beta = acosd(dot_z ./ norm_proj);   % in degrees


% figure
% hold on
% quiver3(cat(2,Xicin,Xicout),cutter.Y,cutter.Z,...
%     edge.normal(:,:,1),edge.normal(:,:,2),edge.normal(:,:,3),'r');
% axis equal

% figure
% hold on
% quiver3(cat(2,Xicin,Xicout),cutter.Yc,cutter.Zc,...
%     edge.normal(:,:,1),edge.normal(:,:,2),edge.normal(:,:,3),'r');
% axis equal

%% input (alpha,beta) to taylor factor file
M_taylor=Taylor_model_gearcut(alpha,beta);
% M_taylor=3*ones(length(mask_edgeall),1);

% reverse to the matrix have nan value
beta_nan=reshape(nan(n,m),[],1);
beta_nan(mask_edgeall)=beta;
beta_nan=reshape(beta_nan,n,m);
alpha_nan=reshape(nan(n,m),[],1);
alpha_nan(mask_edgeall)=alpha;
alpha_nan=reshape(alpha_nan,n,m);

M_nan=reshape(nan(n,m),[],1);
M_nan(mask_edgeall)=M_taylor;
M_nan=reshape(M_nan,n,m);



% surf(reshape(alpha,n,m));axis equal;shading interp
% surf(reshape(beta,n,m));axis equal;shading interp

% %% view Taylor factor
% figure
% surf(cat(2,Xicin,Xicout),cutter.Yc,cutter.Zc,reshape(alpha_nan,n,m),'EdgeColor','none');
% axis equal
% view([90,45])
% grid minor
% % clim([10 25])
% 
% figure
% surf(cat(2,Xicin,Xicout),cutter.Y,cutter.Z,reshape(beta_nan,n,m),'EdgeColor','none');
% axis equal
% view([90,45])
% grid minor
% % clim([62 80])
% 
% % M at different cutting direction
% figure
% surf(cat(2,Xicin,Xicout),cutter.Yc,cutter.Zc,reshape(M_nan,n,m),'EdgeColor','none');
% % set(gca,'linewidth',1.5,'fontsize',14)
% axis equal
% view([90,45])
% grid minor
% % legend('Cube','Goss','Rot-goss')


        
% remain the edge has non-nan value
% seperate edges
intersectindexin=~all(isnan(Xicin),2);
intersectindexout=~all(isnan(Xicout),2);
edge.intersectin=cat(3,cutter.X(intersectindexin,1:end/2),cutter.Y(intersectindexin,1:end/2),cutter.Z(intersectindexin,1:end/2));% concatenate
edge.normalin=edge.normal(intersectindexin,1:end/2,:);
edge.intersectout=cat(3,cutter.X(intersectindexout,end/2+1:end),cutter.Y(intersectindexout,end/2+1:end),cutter.Z(intersectindexout,end/2+1:end));% concatenate
edge.normalout=edge.normal(intersectindexout,end/2+1:end,:);
M_intersectin=mean(M_nan(intersectindexin,1:end/2),2,'omitnan');
M_intersectout=mean(M_nan(intersectindexout,end/2+1:end),2,'omitnan');

% size(edge.normalout)

% figure
% hold on
% % plot3(edge.intersectin(:,1),edge.intersectin(:,2),edge.intersectin(:,3),'b.');
% % quiver3(edge.intersectin(:,1),edge.intersectin(:,2),edge.intersectin(:,3),...
% %     edge.normalin(:,1),edge.normalin(:,2),edge.normalin(:,3),'k')
% plot3(edge.intersectin(:,:,1),edge.intersectin(:,:,2),edge.intersectin(:,:,3),'b.');
% quiver3(edge.intersectin(:,:,1),edge.intersectin(:,:,2),edge.intersectin(:,:,3),...
%     edge.normalin(:,:,1),edge.normalin(:,:,2),edge.normalin(:,:,3),'k')
% % axis equal
% % figure
% % hold on
% plot3(edge.intersectout(:,:,1),edge.intersectout(:,:,2),edge.intersectout(:,:,3),'b.');
% quiver3(edge.intersectout(:,:,1),edge.intersectout(:,:,2),edge.intersectout(:,:,3),...
%     edge.normalout(:,:,1),edge.normalout(:,:,2),edge.normalout(:,:,3),'k')
% axis equal


% force divid 10 or 20 depends on the contact condition, here consider one
% blade contact, so divid 
% % plot
% figure
% hold on
%% use intersect function, in blade
for i=1:size(edge.normalin,1) % edge num
    % cutter plane, defined by normv and p0
    normv=squeeze(edge.normalin(i,1,:));% squeeze(), reduce dimension
    p0=squeeze(edge.intersectin(i,1,:));
    % intersect line on flank
    [seg.ain,anglei]=intersectPlaneMesh(normv,p0,meshain.Vertices,meshain.Faces,meshain.FaceNormals);
    [seg.bin,~]=intersectPlaneMesh(normv,p0,meshbin.Vertices,meshbin.Faces,meshbin.FaceNormals);
    % rake angle
    % padding
    s.aftin=padding(s.aftin,seg.ain);
    s.befin=padding(s.befin,seg.bin);
    edge.rakeanglein=padding(edge.rakeanglein,anglei);


    %% B type of cutting forces, focus on cutting force, Habibi,et.al
    % Ft, cutting force
    [Ftc,Ffc,Frc,dAin]=cal_force(seg.ain,seg.bin,M_intersectin(i));
    F.tcin=cat(1,F.tcin,Ftc);
    F.fcin=cat(1,F.fcin,Ffc);
    F.rcin=cat(1,F.rcin,Frc);
    % Hv.in=padding(Hv.in,Hv);

    dA.int=cat(1,dA.int,dAin);

    % plot3(segmentsa(:,1),segmentsa(:,2),segmentsa(:,3),'ro')
    % plot3(segmentsb(:,1),segmentsb(:,2),segmentsb(:,3),'bo')
    % plot3(edge.intersect(i,:,1),edge.intersect(i,:,2),edge.intersect(i,:,3),'k-')    
end

    % reshape s from nxm to nxmx3
    [n1,m1]=size(s.aftin);[n2,m2]=size(s.befin);
    s.aftin=[s.aftin(:, 1:3:m1), s.aftin(:, 2:3:m1), s.aftin(:, 3:3:m1)];
    s.befin=[s.befin(:, 1:3:m2), s.befin(:, 2:3:m2), s.befin(:, 3:3:m2)];
    s.aftin=reshape(s.aftin,n1,m1/3,3);
    s.befin=reshape(s.befin,n2,m2/3,3);
    % 2nd dimension 106-107
    if size(s.befin,2)<size(edge.intersectin,1)
     s.befin=padarray(s.befin,[0,size(edge.intersectin,1)-size(s.befin,2),0],nan,'pre');
    end
    if size(s.aftin,2)<size(edge.intersectin,1)
     s.aftin=padarray(s.aftin,[0,size(edge.intersectin,1)-size(s.aftin,2),0],nan,'pre');
    end
    % calc hardness
    tu_in=pdist2(reshape(s.befin,[],3),reshape(s.aftin,[],3),'euclidean','smallest',1);
    Hv_in=nan(size(s.aftin,1),size(s.aftin,2));
    tu_in=reshape(tu_in,[],size(edge.normalin,1));
    for i=1:size(edge.normalin,1)
        minimal_t_index=find(tu_in(:,i)>3e-3);
        tu_ini=tu_in(:,i);
        tu=tu_ini(minimal_t_index);    
        % 
        M=M_intersectin(i);
        para_cutting_model;
        Hv_ini=Hv_in(:,i);
        Hv_ini(minimal_t_index)=Hv;
        Hv_in(:,i)=Hv_ini;
    end




    %% use intersect function, out blade
for i=1:size(edge.normalout,1) % edge num
    % cutter plane, defined by normv and p0
    normv=squeeze(edge.normalout(i,1,:));% squeeze(), reduce dimension
    p0=squeeze(edge.intersectout(i,1,:));
    % intersect line on flank
    [seg.aout,angleout]=intersectPlaneMesh(normv,p0,meshaout.Vertices,meshaout.Faces,meshain.FaceNormals);
    [seg.bout,~]=intersectPlaneMesh(normv,p0,meshbout.Vertices,meshbout.Faces,meshain.FaceNormals);
    % padding
    s.aftout=padding(s.aftout,seg.aout);
    s.befout=padding(s.befout,seg.bout);
    edge.rakeanglein=padding(edge.rakeangleout,angleout);

    %% B type of cutting forces, focus on cutting force, Habibi,et.al
    % Ft, cutting force
    [Ftc,Ffc,Frc,dAout]=cal_force(seg.aout,seg.bout,M_intersectout(i));
    F.tcout=cat(1,F.tcout,Ftc);
    F.fcout=cat(1,F.fcout,Ffc);
    F.rcout=cat(1,F.rcout,Frc);

    dA.outt=cat(1,dA.outt,dAout);

    % plot3(segmentsa(:,1),segmentsa(:,2),segmentsa(:,3),'ro')
    % plot3(segmentsb(:,1),segmentsb(:,2),segmentsb(:,3),'bo')
    % plot3(edge.intersect(i,:,1),edge.intersect(i,:,2),edge.intersect(i,:,3),'k-')    
end
% figure
% hold on
% plot3(s.befout(:,:,1),s.befout(:,:,2),s.befout(:,:,3),'r.')
% plot3(s.aftout(:,:,1),s.aftout(:,:,2),s.aftout(:,:,3),'b.')
% axis equal

    % reshape s from nxm to nxmx3
    [n1,m1]=size(s.aftout);[n2,m2]=size(s.befout);
    s.aftout=[s.aftout(:, 1:3:m1), s.aftout(:, 2:3:m1), s.aftout(:, 3:3:m1)];
    s.befout=[s.befout(:, 1:3:m2), s.befout(:, 2:3:m2), s.befout(:, 3:3:m2)];
    s.aftout=reshape(s.aftout,n1,round(m1/3),3);
    s.befout=reshape(s.befout,n2,round(m2/3),3);
    
    if size(s.befout,2)<size(edge.intersectout,1)
     s.befout=padarray(s.befout,[0,size(edge.intersectout,1)-size(s.befout,2),0],nan,'pre');
    end
    if size(s.aftout,2)<size(edge.intersectout,1)
     s.aftout=padarray(s.aftout,[0,size(edge.intersectout,1)-size(s.aftout,2),0],nan,'pre');
    end
    % calc hardness
    tu_out=pdist2(reshape(s.befout,[],3),reshape(s.aftout,[],3),'euclidean','smallest',1);
    Hv_out=nan(size(s.aftout,1),size(s.aftout,2));
    tu_out=reshape(tu_out,[],size(edge.normalout,1));
    for i=1:size(edge.normalout,1)
        minimal_t_index=find(tu_out(:,i)>3e-3);
        tu_outi=tu_out(:,i);
        tu=tu_outi(minimal_t_index);    
        % 
        M=M_intersectout(i);
        para_cutting_model;
        Hv_outi=Hv_out(:,i);
        Hv_outi(minimal_t_index)=Hv;
        Hv_out(:,i)=Hv_outi;
    end
    % integrate right and left Hv
    Hv_total=[reshape(Hv_in/10^6,[],1);reshape(Hv_out/10^6,[],1)];
    

    % figure
    % surf(s.aftout(:,:,1),s.aftout(:,:,2),s.aftout(:,:,3),'EdgeColor','none');
    % axis equal
    % %% view hardness
    % % figure
    % % surf(Xicout,cutter.Yc(:,end/2+1:end),cutter.Zc(:,end/2+1:end),Hv_out,'EdgeColor','none');
    % % axis equal
    % % view([90,45])
    % % grid minor
    % pc  = pointCloud(reshape(s.aftout,[],3),'Intensity',reshape(Hv_out/10^6,[],1));
    % pcshow(pc,'ColorSource','Intensity','MarkerSize',50) % force coloring intensity val
    % colormap parula
    % c  = colorbar;
    % c.Label.String='Hv (MPa)';
    pc  = pointCloud([reshape(s.aftin,[],3);reshape(s.aftout,[],3)],...
        'Intensity',Hv_total);
    pcshow(pc,'ColorSource','Intensity','MarkerSize',50) % force coloring intensity val
    colormap parula
    clim([430,720])
    c  = colorbar;
    c.Label.String='Hv (MPa)';
    view([90,45])




    % expand to num of simu.timemeshnum 
    F.tcin=[F.tcin;zeros(simu.timemeshnum-size(F.tcin,1),1)];
    F.fcin=[F.fcin;zeros(simu.timemeshnum-size(F.fcin,1),1)];
    F.rcin=[F.rcin;zeros(simu.timemeshnum-size(F.rcin,1),1)];
    dA.int=[dA.int;zeros(simu.timemeshnum-size(dA.int,1),1)];

    F.tcout=[F.tcout;zeros(simu.timemeshnum-size(F.tcout,1),1)];
    F.fcout=[F.fcout;zeros(simu.timemeshnum-size(F.fcout,1),1)];
    F.rcout=[F.rcout;zeros(simu.timemeshnum-size(F.rcout,1),1)];
    dA.outt=[dA.outt;zeros(simu.timemeshnum-size(dA.outt,1),1)];


% end


% close all

% padding function
function s=padding(s,seg)
    if isempty(s)
        s=seg;
    elseif size(seg,1)>size(s,1)
        sa_pad=nan(size(seg,1)-size(s,1),size(s,2));
        sa=cat(1,s,sa_pad);
        s=cat(2,sa,seg);
    elseif size(seg,1)==size(s,1)
        s=cat(2,s,seg);
    else 
        sa_pad=nan(size(s,1)-size(seg,1),size(seg,2));
        sa=cat(1,seg,sa_pad);
        s=cat(2,s,sa);
    end
end