function [F,s,dA,edge]=cal_chip_profile_incline_seperate_edge_iso(XW_aft,XW_bef,indexin,indexout,gear,cutter,edge,machineset,simu,F,dA)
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

% reconstruct surfacemesh
meshain = pointcloud2surfacemesh(pcCloudaftin);
meshaout = pointcloud2surfacemesh(pcCloudaftout);
meshbin = pointcloud2surfacemesh(pcCloudbefin);
meshbout = pointcloud2surfacemesh(pcCloudbefout);
% % plot, mesh contains vertices and faces
% surfaceMeshShow(meshain);
% % hold on;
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


        
% remain the edge has non-nan value
% seperate edges
intersectindexin=~all(isnan(Xicin),2);
intersectindexout=~all(isnan(Xicout),2);
edge.intersectin=cat(3,cutter.X(intersectindexin,1:end/2),cutter.Y(intersectindexin,1:end/2),cutter.Z(intersectindexin,1:end/2));% concatenate
edge.normalin=edge.normal(intersectindexin,1:end/2,:);
edge.intersectout=cat(3,cutter.X(intersectindexout,end/2+1:end),cutter.Y(intersectindexout,end/2+1:end),cutter.Z(intersectindexout,end/2+1:end));% concatenate
edge.normalout=edge.normal(intersectindexout,end/2+1:end,:);
% M_intersectin=mean(M_nan(intersectindexin,1:end/2),2,'omitnan');
% M_intersectout=mean(M_nan(intersectindexout,end/2+1:end),2,'omitnan');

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

Ktall=[];
% force divid 10 or 20 depends on the contact condition, here consider one
% blade contact, so divid 
% % plot
% figure
% hold on
%% use intersect function, in blade
for i=1:size(edge.normalin,1) % edge num
    % i=1
    % cutter plane, defined by normv and p0
    normv=squeeze(edge.normalin(i,1,:));% squeeze(), reduce dimension
    p0=squeeze(edge.intersectin(i,1,:));
    % intersect line on flank
    if ~isnan(meshain.Vertices)
        [seg.ain,anglei]=intersectPlaneMesh(normv,p0,meshain.Vertices,meshain.Faces,meshain.FaceNormals);
        [seg.bin,~]=intersectPlaneMesh(normv,p0,meshbin.Vertices,meshbin.Faces,meshbin.FaceNormals);
        % align the points on the cutting edge
        seg.ain=align_points_ontheline(seg.ain);
        seg.bin=align_points_ontheline(seg.bin);
    
        % % view
        % figure
        % hold on
        % plot3(seg.ain(:,1),seg.ain(:,2),seg.ain(:,3),'r-');
        % plot3(seg.bin(:,1),seg.bin(:,2),seg.bin(:,3),'b-');
        % axis equal
    
        % rake angle
        % padding
        s.aftin=padding(s.aftin,seg.ain);
        s.befin=padding(s.befin,seg.bin);
        edge.rakeanglein=padding(edge.rakeanglein,anglei);
    
    
        %% B type of cutting forces, focus on cutting force, Habibi,et.al
        % Ft, cutting force
        [Ftc,Ffc,Frc,dAin,dD,ds,Kt]=cal_force_iso(seg.ain,seg.bin);
        F.tcin=cat(1,F.tcin,Ftc);
        F.fcin=cat(1,F.fcin,Ffc);
        F.rcin=cat(1,F.rcin,Frc);
    
        dA.int=cat(1,dA.int,dAin);
        Ktall=[Ktall;Kt];
    
        % plot3(segmentsa(:,1),segmentsa(:,2),segmentsa(:,3),'ro')
        % plot3(segmentsb(:,1),segmentsb(:,2),segmentsb(:,3),'bo')
        % plot3(edge.intersect(i,:,1),edge.intersect(i,:,2),edge.intersect(i,:,3),'k-')  
    end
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

    %% use intersect function, out blade
for i=1:size(edge.normalout,1) % edge num
    % cutter plane, defined by normv and p0
    % i=38;
    normv=squeeze(edge.normalout(i,1,:));% squeeze(), reduce dimension
    p0=squeeze(edge.intersectout(i,1,:));
    % intersect line on flank
    if ~isnan(meshaout.Vertices)
        [seg.aout,angleout]=intersectPlaneMesh(normv,p0,meshaout.Vertices,meshaout.Faces,meshaout.FaceNormals);
        [seg.bout,~]=intersectPlaneMesh(normv,p0,meshbout.Vertices,meshbout.Faces,meshbout.FaceNormals);
        % align the points on the cutting edge
        seg.aout=align_points_ontheline(seg.aout);
        seg.bout=align_points_ontheline(seg.bout);
        % % view
        % figure
        % hold on
        % plot3(seg.aout(:,1),seg.aout(:,2),seg.aout(:,3),'r-');
        % plot3(seg.bout(:,1),seg.bout(:,2),seg.bout(:,3),'b-');
        % axis equal
    
        % padding
        s.aftout=padding(s.aftout,seg.aout);
        s.befout=padding(s.befout,seg.bout);
        edge.rakeanglein=padding(edge.rakeangleout,angleout);
    
        %% B type of cutting forces, focus on cutting force, Habibi,et.al
        % Ft, cutting force
        [Ftc,Ffc,Frc,dAout,dD,ds]=cal_force_iso(seg.aout,seg.bout);
        F.tcout=cat(1,F.tcout,Ftc);
        F.fcout=cat(1,F.fcout,Ffc);
        F.rcout=cat(1,F.rcout,Frc);
    
        dA.outt=cat(1,dA.outt,dAout);
    
        % plot3(segmentsa(:,1),segmentsa(:,2),segmentsa(:,3),'ro')
        % plot3(segmentsb(:,1),segmentsb(:,2),segmentsb(:,3),'bo')
        % plot3(edge.intersect(i,:,1),edge.intersect(i,:,2),edge.intersect(i,:,3),'k-') 
    end
end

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


    % expand to num of simu.timemeshnum 
    F.tcin=[F.tcin;zeros(simu.timemeshnum-size(F.tcin,1),1)];
    F.fcin=[F.fcin;zeros(simu.timemeshnum-size(F.fcin,1),1)];
    F.rcin=[F.rcin;zeros(simu.timemeshnum-size(F.rcin,1),1)];
    dA.int=[dA.int;zeros(simu.timemeshnum-size(dA.int,1),1)];

    F.tcout=[F.tcout;zeros(simu.timemeshnum-size(F.tcout,1),1)];
    F.fcout=[F.fcout;zeros(simu.timemeshnum-size(F.fcout,1),1)];
    F.rcout=[F.rcout;zeros(simu.timemeshnum-size(F.rcout,1),1)];
    dA.outt=[dA.outt;zeros(simu.timemeshnum-size(dA.outt,1),1)];


end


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