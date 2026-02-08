function [F,s,edge]=cal_chip_profile_incline(XW_aft,XW_bef,gear,cutter,edge,machineset,F,s)
%% this file is used to project the ucg on the tool surface
% gain the chip shape from generating.m
% remesh ucg
% remove nan
XW_aft(isinf(XW_aft) | isnan(XW_aft)) = [];
gear.aY(isinf(gear.aY) | isnan(gear.aY)) = [];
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
Xic=griddata(reshape(gear.aY,[],1),reshape(gear.aZ,[],1),reshape(XW_aft,[],1),...
            cutter.Y,cutter.Z);

% reverse back
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.machinerootangle));
[XW_aft,gear.aY,gear.aZ]=mroty(XW_aft,gear.aY,gear.aZ,rad2deg(machineset.machinerootangle));

        
% remain the edge has non-nan value
intersectindex=~all(isnan(Xic),2);
edge.intersect=cat(3,cutter.X(intersectindex,:),cutter.Y(intersectindex,:),cutter.Z(intersectindex,:));% concatenate
edge.normal=edge.normal(intersectindex,:,:);


% generate mesh by ball-pivot method
pcCloudaft=pointCloud([XW_aft',gear.aY',gear.aZ']);
pcCloudbef=pointCloud([XW_bef',gear.cY',gear.cZ']);
[mesha,~]=pc2surfacemesh(pcCloudaft,'ball-pivot');
[meshb,~]=pc2surfacemesh(pcCloudbef,'ball-pivot');
% % plot, mesh contains vertices and faces
% surfaceMeshShow(mesh)


% force divid 10 or 20 depends on the contact condition, here consider one
% blade contact, so divid 
% % plot
figure
hold on
% use intersect function
for i=1:size(edge.normal,1) % edge num
    % cutter plane, defined by normv and p0
    normv=squeeze(edge.normal(i,1,:));% squeeze(), reduce dimension
    p0=squeeze(edge.intersect(i,1,:));
    % intersect line on flank
    segmentsa=intersectPlaneMesh(normv,p0,mesha.Vertices,mesha.Faces);
    segmentsb=intersectPlaneMesh(normv,p0,meshb.Vertices,meshb.Faces);
    % padding
    s.aft=padding(s.aft,segmentsa);
    s.bef=padding(s.bef,segmentsb);

    %% B type of cutting forces, focus on cutting force, Habibi,et.al
    % Ft, cutting force
    [Ftc,Ffc,Frc]=cal_force(segmentsa,segmentsb);
    F.tc=cat(1,F.tc,Ftc);
    F.fc=cat(1,F.fc,Ffc);
    F.rc=cat(1,F.rc,Frc);

    plot3(segmentsa(:,1),segmentsa(:,2),segmentsa(:,3),'ro')
    plot3(segmentsb(:,1),segmentsb(:,2),segmentsb(:,3),'bo')
    plot3(edge.intersect(i,:,1),edge.intersect(i,:,2),edge.intersect(i,:,3),'k-')    
end

    % reshape s from nxm to nxmx3
    [n1,m1]=size(s.aft);[n2,m2]=size(s.bef);
    s.aft=[s.aft(:, 1:3:m1), s.aft(:, 2:3:m1), s.aft(:, 3:3:m1)];
    s.bef=[s.bef(:, 1:3:m2), s.bef(:, 2:3:m2), s.bef(:, 3:3:m2)];
    s.aft=reshape(s.aft,n1,m1/3,3);
    s.bef=reshape(s.bef,n2,m2/3,3);


    % reshape s from nxm to nxmx3
    [n1,m1]=size(s.aft);[n2,m2]=size(s.bef);
    s.aft=[s.aft(:, 1:3:m1), s.aft(:, 2:3:m1), s.aft(:, 3:3:m1)];
    s.bef=[s.bef(:, 1:3:m2), s.bef(:, 2:3:m2), s.bef(:, 3:3:m2)];
    s.aft=reshape(s.aft,n1,m1/3,3);
    s.bef=reshape(s.bef,n2,m2/3,3);

end


% close all

% padding function
function s=padding(s,seg)
    if size(seg,1)>size(s,1)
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