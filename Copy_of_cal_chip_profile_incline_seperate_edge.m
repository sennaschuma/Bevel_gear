function [F,s,edge]=cal_chip_profile_incline_seperate_edge(XW_aft,XW_bef,indexin,indexout,gear,cutter,edge,machineset,F,s)
%% this file is used to project the ucg on the tool surface
% edge was seperated into in and out parts
% gain the chip shape from generating.m
% remesh ucg
% remove nan
% X
XW_aftin=XW_aft(indexin);XW_aftout=XW_aft(indexout);
XW_aftin(isinf(XW_aftin) | isnan(XW_aftin)) = [];
XW_aftout(isinf(XW_aftout) | isnan(XW_aftout)) = [];
XW_aft(isinf(XW_aft) | isnan(XW_aft)) = [];
% Y
gear.aYin=gear.aY(indexin);gear.aYout=gear.aY(indexout);
gear.aYin(isinf(gear.aYin) | isnan(gear.aYin)) = [];
gear.aYout(isinf(gear.aYout) | isnan(gear.aYout)) = [];
gear.aY(isinf(gear.aY) | isnan(gear.aY)) = [];
% Z
gear.aZin=gear.aZ(indexin);gear.aZout=gear.aZ(indexout);
gear.aZin(isinf(gear.aZin) | isnan(gear.aZin)) = [];
gear.aZout(isinf(gear.aZout) | isnan(gear.aZout)) = [];
gear.aZ(isinf(gear.aZ) | isnan(gear.aZ)) = [];
XW_bef(isinf(XW_bef) | isnan(XW_bef)) = [];
gear.cY(isinf(gear.cY) | isnan(gear.cY)) = [];
gear.cZ(isinf(gear.cZ) | isnan(gear.cZ)) = [];

% 定位参与切削的edge
% reverse for check
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,-1*rad2deg(machineset.machinerootangle));
[XW_aft,gear.aY,gear.aZ]=mroty(XW_aft,gear.aY,gear.aZ,-1*rad2deg(machineset.machinerootangle));
% [XW_bef,gear.cY,gear.cZ]=mroty(XW_bef,gear.cY,gear.cZ,-1*rad2deg(machineset.machinerootangle));

% interplation method
Xicin=griddata(reshape(gear.aY,[],1),reshape(gear.aZ,[],1),reshape(XW_aft,[],1),...
            cutter.Y(:,1:end/2),cutter.Z(:,1:end/2));
Xicout=griddata(reshape(gear.aY,[],1),reshape(gear.aZ,[],1),reshape(XW_aft,[],1),...
            cutter.Y(:,end/2+1:end),cutter.Z(:,end/2+1:end));

% reverse back
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.machinerootangle));
[XW_aft,gear.aY,gear.aZ]=mroty(XW_aft,gear.aY,gear.aZ,rad2deg(machineset.machinerootangle));

        
% remain the edge has non-nan value
% seperate edges
intersectindexin=~all(isnan(Xicin),2);
intersectindexout=~all(isnan(Xicout),2);
edge.intersectin=cat(3,cutter.X(intersectindexin,:),cutter.Y(intersectindexin,:),cutter.Z(intersectindexin,:));% concatenate
edge.normalin=edge.normal(intersectindexin,:,:);
edge.intersectout=cat(3,cutter.X(intersectindexout,:),cutter.Y(intersectindexout,:),cutter.Z(intersectindexout,:));% concatenate
edge.normalout=edge.normal(intersectindexout,:,:);


% generate mesh by ball-pivot method
% pcCloudaft=pointCloud([XW_aft',gear.aY',gear.aZ']);
pcCloudaftin=pointCloud([XW_aftin,gear.aYin,gear.aZin]);
pcCloudaftout=pointCloud([XW_aftout,gear.aYout,gear.aZout]);
pcCloudbef=pointCloud([XW_bef',gear.cY',gear.cZ']);
% [mesha,~]=pc2surfacemesh(pcCloudaft,'ball-pivot');
[meshain,~]=pc2surfacemesh(pcCloudaftin,'ball-pivot');
[meshaout,~]=pc2surfacemesh(pcCloudaftout,'ball-pivot');
[meshb,~]=pc2surfacemesh(pcCloudbef,'ball-pivot');
% % plot, mesh contains vertices and faces
% surfaceMeshShow(mesh)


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
    seg.ain=intersectPlaneMesh(normv,p0,meshain.Vertices,meshain.Faces);
    seg.bin=intersectPlaneMesh(normv,p0,meshb.Vertices,meshb.Faces);
    seg.ain
    % padding
    s.aftin=padding(s.aftin,seg.ain);
    s.befin=padding(s.befin,seg.bin);

    %% B type of cutting forces, focus on cutting force, Habibi,et.al
    % Ft, cutting force
    [Ftc,Ffc,Frc]=cal_force(seg.ain,seg.bin);
    F.tcin=cat(1,F.tcin,Ftc);
    F.fcin=cat(1,F.fcin,Ffc);
    F.rcin=cat(1,F.rcin,Frc);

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


    %% use intersect function, out blade
for i=1:size(edge.normalout,1) % edge num
    % cutter plane, defined by normv and p0
    normv=squeeze(edge.normalout(i,1,:));% squeeze(), reduce dimension
    p0=squeeze(edge.intersectout(i,1,:));
    % intersect line on flank
    seg.aout=intersectPlaneMesh(normv,p0,meshaout.Vertices,meshaout.Faces);
    seg.bout=intersectPlaneMesh(normv,p0,meshb.Vertices,meshb.Faces);
    % padding
    s.aftout=padding(s.aftout,seg.aout);
    s.befout=padding(s.befout,seg.bout);

    %% B type of cutting forces, focus on cutting force, Habibi,et.al
    % Ft, cutting force
    [Ftc,Ffc,Frc]=cal_force(seg.aout,seg.bout);
    F.tcout=cat(1,F.tcout,Ftc);
    F.fcout=cat(1,F.fcout,Ffc);
    F.rcout=cat(1,F.rcout,Frc);

    % plot3(segmentsa(:,1),segmentsa(:,2),segmentsa(:,3),'ro')
    % plot3(segmentsb(:,1),segmentsb(:,2),segmentsb(:,3),'bo')
    % plot3(edge.intersect(i,:,1),edge.intersect(i,:,2),edge.intersect(i,:,3),'k-')    
end

    % reshape s from nxm to nxmx3
    [n1,m1]=size(s.aftout);[n2,m2]=size(s.befout);
    s.aftout=[s.aftout(:, 1:3:m1), s.aftout(:, 2:3:m1), s.aftout(:, 3:3:m1)];
    s.befout=[s.befout(:, 1:3:m2), s.befout(:, 2:3:m2), s.befout(:, 3:3:m2)];
    s.aftout=reshape(s.aftout,n1,m1/3,3);
    s.befout=reshape(s.befout,n2,m2/3,3);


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