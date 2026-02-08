% this file is used to calculate the instaneous rake angle
% ---------------------------------------------------------
% trace the actural cutting edge
% cutting edge = row of cutter matrix
%% choose edge occurred cutting
% remove nan value
gear_aft=[reshape(XW_aft,[],1),reshape(gear.aY,[],1),reshape(gear.aZ,[],1)];

gear_aft=gear_aft(~isnan(gear_aft(:,1)),:);
% define boundary of gear_aft
bdaft=boundary_delaunay(gear_aft);
% edge indices at ucg
insidecutter=inpolygon(cutter.X,cutter.Y,bdaft(:,1),bdaft(:,2));
rowindices=find(any(insidecutter,2));
% plot for confirm
figure(3)
surf(XW_aft,gear.aY,gear.aZ,...
    'facecolor','k','facealpha',0.5)
hold on
surf(cutter.X(rowindices,:),cutter.Y(rowindices,:),cutter.Z(rowindices,:),...
    'facecolor','r','facealpha',0.5)
axis equal

%% calculate the angle between v1⊥cutter_surf and v2⊥work_surf
% pcnormal function of pointcloud
gptCloud=pointCloud(gear_aft);
% Estimate normals using k-nearest neighbors for local surface fitting
k = 10;  % Number of neighbors to use for normal estimation
v_work = pcnormals(gptCloud, k);
% figure(4); 
% plot3(gear_aft(:,1), gear_aft(:,2), gear_aft(:,3), '.'); 
% hold on;
% quiver3(gear_aft(:,1), gear_aft(:,2), gear_aft(:,3), ...
%         v_work(:,1), v_work(:,2), v_work(:,3), ...
%         'r'); 
% axis equal; grid on;
% view(90,45)

vnsurf=zeros(length(rowindices),size(cutter.X,2),3);
for i=1:length(rowindices)
    for j=2:size(cutter.X,2)-1
        vector1=[cutter.X(i,j-1),cutter.Y(i,j-1),cutter.Z(i,j-1)]-[cutter.X(i,j),cutter.Y(i,j),cutter.Z(i,j)];
        vector2=[cutter.X(i,j),cutter.Y(i,j),cutter.Z(i,j)]-[cutter.X(i,j+1),cutter.Y(i,j+1),cutter.Z(i,j+1)];
        % cross product to find the normal vector
        ax = cross(vector1,vector2);
        vnsurf(i,j,:)=ax./norm(ax);
    end
end
u=vnsurf(:,:,1);v=vnsurf(:,:,2);w=vnsurf(:,:,3);
figure(5); 
surf(cutter.X(rowindices,:),cutter.Y(rowindices,:),cutter.Z(rowindices,:),...
    'facecolor','r','facealpha',0.5); 
hold on;
quiver3(cutter.X(rowindices,:),cutter.Y(rowindices,:),cutter.Z(rowindices,:), ...
        u,  v,  w, ...
        'r'); 
axis equal; grid on;
view(90,45)