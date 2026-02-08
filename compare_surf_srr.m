%% This file is to compare standard surface and simulated surface
clc;
clear;
close all;

%% Read gear
% real machined shape
fv1 = stlread('./3dscan-gear/con-steel-2.stl');
[mrx,mry,mrz] = extract_real_machined_shape250611(fv1);
% vericut shape
fv2 = stlread('./3dscan-gear/multicondition.stl');
[X,Y,Z] = extract_vericut_shape(fv2);
close all

% traslate up circle center to origin
% M1 = makehgtform('translate',-centerpn,'zrotate',1.01*pi);
% alpha value - transparency
% plot
figure(1)
plot3(mrx,mry,mrz,'r.');
hold on
% SGA_0=M1*[stand_gear_aligned, ones(size(stand_gear_aligned,1),1)]';
% SGA_t=SGA_0';
% SGA=SGA_t(1:(end-1), 1:(end-1));
% plot3(SGA(:,1),SGA(:,2),SGA(:,3),'b.');
plot3(X,Y,Z,'b.')
axis equal;grid on;view([90,45])
hold off
xlabel('x');ylabel('y');

%% translate to make the pitch cone apex to origin
% face width 16,face angle 50.633, pitch diameter...
M2 = makehgtform('translate',[0 0 -(35-12.46)]);
SGA_1=(M2*[[X Y Z], ones(size(X,1),1)]')';
SGA=SGA_1(1:(end-1), 1:(end-1));

gearXe=mrx;gearYe=mry;gearZe=mrz;
geare=(M2*[gearXe,gearYe,gearZe,ones(size(gearXe,1),1)]')';

figure(2)
% surf(reshape(geare(:,1),5222,509),reshape(geare(:,2),5222,509),reshape(geare(:,3),5222,509))
% shading interp
% axis equal
% the points on the pitch plane
indexm=find(geare(:,1).^2+geare(:,2).^2==(geare(:,3).*tan(deg2rad(45))).^2);
gearpi=geare(indexm);

hold on
plot3(SGA(:,1),SGA(:,2),SGA(:,3),'b.'); 
axis equal;grid on;view([1,1,1])

hold off

%% rotate to the ground
M3 = makehgtform('yrotate',-0.25*pi);
%rotate machined gear
gear_f=(M3*[geare(:,1),geare(:,2),geare(:,3),ones(size(geare,1),1)]')';
gear_ff=[gear_f(:,1),gear_f(:,2),gear_f(:,3)];

% rotate stand gear
SGA_2=(M3*[SGA, ones(size(SGA,1),1)]')';
SGA_2=SGA_2(1:(end-1), 1:(end-1));
SG1=SGA_2(:,1);SG2=SGA_2(:,2);SG3=SGA_2(:,3);
% remove the below plane
indexzmin=find(SG3>-5.5);
SGA=[SG1(indexzmin) SG2(indexzmin) SG3(indexzmin)];
%plot
figure
hold on
plot3(SGA(:,1),SGA(:,2),SGA(:,3),'b.')
plot3(gear_f(:,1),gear_f(:,2),gear_f(:,3),'r.')
axis equal
hold off
%------------20250612 17:44
% [mesht,distances]=testknn(gear_ff,SGA);% SGA is the targetpoints
close all

% 3つの歯面
[SGA_leftx,SGA_bottom,SGA_rightx]=segment_gear(SGA);

figure(5)
plot3(SGA_leftx(:,1),SGA_leftx(:,2),SGA_leftx(:,3),'b.');
hold on
plot3(SGA_bottom(:,1),SGA_bottom(:,2),SGA_bottom(:,3),'ko');
plot3(SGA_rightx(:,1),SGA_rightx(:,2),SGA_rightx(:,3),'r.');
hold off
axis equal
legend("Convex flank","Root surface","Concave flank")


% % rotate the ground before mesh
% % rotate spiral angle
% M4 = makehgtform('zrotate',-35/180*pi);
% %rotate machined gear
% SGA_leftxr=(M4*[SGA_leftx(:,1),SGA_leftx(:,2),SGA_leftx(:,3),ones(size(SGA_leftx,1),1)]')';
% SGA_rightxr=(M4*[SGA_rightx(:,1),SGA_rightx(:,2),SGA_rightx(:,3),ones(size(SGA_rightx,1),1)]')';
% gear_fff=(M4*[gear_ff(:,1),gear_ff(:,2),gear_ff(:,3),ones(size(gear_ff,1),1)]')';
% % rotate 90 angle
% M5 = makehgtform('xrotate',-90/180*pi);
% M6 = makehgtform('xrotate',90/180*pi);
% 
% SGA_leftxrr=(M5*[SGA_leftxr(:,1),SGA_leftxr(:,2),SGA_leftxr(:,3),ones(size(SGA_leftxr,1),1)]')';
% SGA_rightxrr=(M6*[SGA_rightxr(:,1),SGA_rightxr(:,2),SGA_rightxr(:,3),ones(size(SGA_rightxr,1),1)]')';
% gear_fffl=(M5*[gear_fff(:,1),gear_fff(:,2),gear_fff(:,3),ones(size(gear_fff,1),1)]')';
% gear_fffr=(M6*[gear_fff(:,1),gear_fff(:,2),gear_fff(:,3),ones(size(gear_fff,1),1)]')';
% 
% % REMESH the simulation shape
% Xl=SGA_leftx(:,1);Yl=SGA_leftx(:,2);Zl=SGA_leftx(:,3);
% Xr=SGA_rightx(:,1);Yr=SGA_rightx(:,2);Zr=SGA_rightx(:,3);
% % You can interpolate over the mesh (e.g., using scatteredInterpolant),1000x1000
% [Xq, Yq] = meshgrid(linspace(min(Xl), max(Xl), 1000), linspace(min(Yl), max(Yl), 1000));
% Zq = griddata(Xl, Yl, Zl, Xq, Yq, 'cubic'); 
% SGA_leftxr=[reshape(Xq,[],1),reshape(Yq,[],1),reshape(Zq,[],1)];
% [Xp, Yp] = meshgrid(linspace(min(Xr), max(Xr), 1000), linspace(min(Yr), max(Yr), 1000));
% Zp = griddata(Xr, Yr, Zr, Xp, Yp, 'cubic'); 
% SGA_rightxr=[reshape(Xp,[],1),reshape(Yp,[],1),reshape(Zp,[],1)];
% 
% figure
% hold on
% plot3(SGA_leftxr(:,1),SGA_leftxr(:,2),SGA_leftxr(:,3),'b.')
% plot3(SGA_rightxr(:,1),SGA_rightxr(:,2),SGA_rightxr(:,3),'r.')
% plot3(gear_fffl(:,1),gear_fffl(:,2),gear_fffl(:,3),'k.')
% % plot3(gear_fffl(:,1),gear_fffl(:,2),gear_fffl(:,3),'k.')
% axis equal
% hold off
% 
% 
% % find the nearest point
% [idxl, ~] = knnsearch(gear_fffl(:,1:end-1), SGA_leftxr, 'K', 1);
% Pointsnearl=gear_ffflr(idxl,:);% the reason for the sparse dots
% 
% [idxr, ~] = knnsearch(gear_fffr(:,1:end-1), SGA_rightxr, 'K', 1);
% Pointsnearr=gear_ff(unique(idxr),:);% the reason for the sparse dots
% 
% % remesh the machined shape
% [X1, Y1] = meshgrid(linspace(min(Pointsnearl(:,1)), max(Pointsnearl(:,1)), 1000),linspace(min(Pointsnearl(:,2)), max(Pointsnearl(:,2)), 1000));
% Z1 = griddata(Pointsnearl(:,1), Pointsnearl(:,2), Pointsnearl(:,3), X1, Y1, 'cubic'); 
% 
% [X2, Y2] = meshgrid(linspace(min(Pointsnearr(:,1)), max(Pointsnearr(:,1)), 1000),linspace(min(Pointsnearr(:,2)), max(Pointsnearr(:,2)), 1000));
% Z2 = griddata(Pointsnearr(:,1), Pointsnearr(:,2), Pointsnearr(:,3), X2, Y2, 'cubic'); 
% 
% Pointsnl=[reshape(X1,[],1),reshape(Y1,[],1),reshape(Z1,[],1)];
% Pointsnr=[reshape(X2,[],1),reshape(Y2,[],1),reshape(Z2,[],1)];
% 
% figure(6)
% plot3(SGA_leftxr(:,1), SGA_leftxr(:,2), SGA_leftxr(:,3),'b.');
% hold on
% plot3(SGA_rightxr(:,1), SGA_rightxr(:,2), SGA_rightxr(:,3),'r.');
% plot3(Pointsnl(:,1),Pointsnl(:,2),Pointsnl(:,3),'k.');
% plot3(Pointsnr(:,1),Pointsnr(:,2),Pointsnr(:,3),'k.');
% % plot3(Pointsnearr(:,1),Pointsnearr(:,2),Pointsnearr(:,3),'k.');
% % plot3(SGA_rightxr(:,1),SGA_rightxr(:,2),SGA_rightxr(:,3),'r.');
% hold off
% axis equal
% legend("Convex flank","Concave flank")




% REMESH the simulation shape

Xl=SGA_leftx(:,1);Yl=SGA_leftx(:,2);Zl=SGA_leftx(:,3);
Xr=SGA_rightx(:,1);Yr=SGA_rightx(:,2);Zr=SGA_rightx(:,3);
% You can interpolate over the mesh (e.g., using scatteredInterpolant),1000x1000
[Xq, Yq] = meshgrid(linspace(min(Xl), max(Xl), 1000), linspace(min(Yl), max(Yl), 1000));
Zq = griddata(Xl, Yl, Zl, Xq, Yq, 'cubic'); 
[Xp, Yp] = meshgrid(linspace(min(Xr), max(Xr), 1000), linspace(min(Yr), max(Yr), 1000));
Zp = griddata(Xr, Yr, Zr, Xp, Yp, 'cubic'); 
% Now plot the remeshed surface
figure;
surf(Xq, Yq, Zq);
hold on
surf(Xp, Yp, Zp);
hold off
shading interp;
xlabel('X');
ylabel('Y');
zlabel('Z');
title('Remeshed Surface');

% left flank
[meshtl,distancesl,pnearl]=testknn(gear_ff,[reshape(Xq,[],1),reshape(Yq,[],1),reshape(Zq,[],1)]);% SGA is the targetpoints
% right flank
[meshtr,distancesr,pnearr]=testknn(gear_ff,[reshape(Xp,[],1),reshape(Yp,[],1),reshape(Zp,[],1)]);% SGA is the targetpoints


distanceslr=pdist2([reshape(pnearl.X,[],1),reshape(pnearl.Y,[],1),reshape(pnearl.Z,[],1)],...
    [reshape(Xq,[],1),reshape(Yq,[],1),reshape(Zq,[],1)],'euclidean','Smallest',1);


figure
surf(pnearl.X,pnearl.Y,pnearl.Z,reshape(distanceslr(1,:),1000,1000),'EdgeColor','none')
axis equal
colorbar
clim([0,0.1])
% plot distance
figure
trisurf(meshtl.Faces, meshtl.Vertices(:,1), meshtl.Vertices(:,2), meshtl.Vertices(:,3),...
    min(distancesl,[],2), ...
'FaceColor', 'interp', ...  % interpolated color across faces
'EdgeColor', 'none');       % no wireframe lines
hold on
trisurf(meshtr.Faces, meshtr.Vertices(:,1), meshtr.Vertices(:,2), meshtr.Vertices(:,3),...
    min(distancesr,[],2), ...
'FaceColor', 'interp', ...  % interpolated color across faces
'EdgeColor', 'none');       % no wireframe lines
hold off
axis equal;
% camlight; lighting gouraud;
colorbar; % show color scale
clim([0,0.2])
view([120,45])
xlabel('x [mm]');ylabel('y [mm]');zlabel('z [mm]')

% figure
% trisurf(meshtr.Faces, meshtr.Vertices(:,1), meshtr.Vertices(:,2), meshtr.Vertices(:,3),...
%     min(distancesr,[],2), ...
% 'FaceColor', 'interp', ...  % interpolated color across faces
% 'EdgeColor', 'none');       % no wireframe lines
% 
% axis equal;
% % camlight; lighting gouraud;
% colorbar; % show color scale
% clim([0,0.6])
% view([120,45])
% xlabel('x [mm]');ylabel('y [mm]');zlabel('z [mm]')




% %% try to remesh
% 
% x_range=[35:0.02:45];
% y_range=[-10:0.01:0];
% [X_grid,Y_grid]=meshgrid(x_range,y_range);
% Z_grid_Ideal=griddata(SGA(:,1),SGA(:,2),SGA(:,3),X_grid,Y_grid);
% figure(8);
% plot(X_grid(1,:),mean(Z_grid_Ideal),"k")
% surf(X_grid,Y_grid,Z_grid_Ideal);shading interp;axis equal
% x_Result=Points_Result.Location(:,1);
% y_Result=Points_Result.Location(:,2);
% z_Result=Points_Result.Location(:,3);
% 
% Y_grid_Result=griddata(x_Result,z_Result,y_Result,X_grid,Z_grid);
% hold on;
% plot(X_grid(1,:),mean(Y_grid_Result),"r")
% title("compare of the tooth profile")
% hold off
% grid on
% axis equal
% xlabel('x')


% calculate the gear height error

% load 'stand_mid_line2'
% stand_mid_line=cell2mat({stand_mid_line2.Position}');
% figure(4)
% % plot3(stand_mid_line(:,1),stand_mid_line(:,2),stand_mid_line(:,3),'b.')
% axis equal
% % hold on
% % % define the plane to compare the gear shape
% % [a,b,c,d]=planefit([stand_mid_line(1,:);stand_mid_line(4,:);stand_mid_line(10,:)].');
% % d=-d;
% % % adjust phase
% % M4=makehgtform('zrotate',0.00125*pi);
% % gearXf=reshape(gear_f(:,1),[],1);gearYf=reshape(gear_f(:,2),[],1);gearZf=reshape(gear_f(:,3),[],1);
% % gear_f=(M4*[gearXf,gearYf,gearZf,ones(size(gearXf,1),1)]')';
% % 
% % fx=gear_f(:,1);fy=gear_f(:,2);fz=gear_f(:,3);
% % index_p=find(abs(fx*a+fy*b+fz*c+d)<0.060&fy<-0.46);
% % 
% % plot3(fx(index_p),fy(index_p),fz(index_p),'r.')
% % surf(reshape(gear_f(:,1),5222,509),reshape(gear_f(:,2),5222,509),reshape(gear_f(:,3),5222,509))
% % shading interp
% % axis equal
% % hold off
% % grid off
% % xlabel('x');ylabel('y');zlabel('z')
% % axis equal
% % % view([15,50,30])
% % figure(5)
% % plot3(fx(index_p),fy(index_p),fz(index_p),'r-','Linewidth',2)
% % % surf(reshape(gear_f(:,1),5222,509),reshape(gear_f(:,2),5222,509),reshape(gear_f(:,3),5222,509))
% % % shading interp
% % % axis equal
% % daspect([1 1 1])
% % hold on
% % % interpolate standard gear
% % stand_mid_line=sortrows(stand_mid_line,2);
% % smlx=stand_mid_line(:,1);smly=stand_mid_line(:,2);smlz=stand_mid_line(:,3);
% % stand_mid_line_new=interparc(355,smlx,smly,smlz,'pchip');
% % plot3(stand_mid_line_new(:,1),stand_mid_line_new(:,2),stand_mid_line_new(:,3),'b-','linewidth',1.5)
% % hold off
% % % axis equal
% % ylim([-8,2])
% % view([-90,0,0])
% % set(gca,'fontname','Arial','fontsize',18,'linewidth',1.5,'PlotBoxAspectRatio', [1 1 0.75])
% % legend('Machined gear','Standard gear','fontsize',18,'Location','northeast')
% % % pbaspect([1 1 1])
% % % daspect([1 1 1])
% % box on
% % grid on
% % ylabel('x/mm')
% % zlabel('y/mm')
% % 
% % % cal distance
% % % project to yz plane
% % gear_fxyz_p=[fy(index_p),fz(index_p)];
% % gear_fxyz_p=sortrows(gear_fxyz_p);
% % stand_gear_p=[stand_mid_line_new(:,2), stand_mid_line_new(:,3)];
% % stand_gear_p=sortrows(stand_gear_p);
% % [xy_intersect,xy_base,dist]=cal_distance(stand_mid_line_new(:,2), stand_mid_line_new(:,3),fy(index_p),fz(index_p));
% % % stand_mid_line=sortrows(stand_mid_line,2);
% % % smlx=stand_mid_line(:,1);smly=stand_mid_line(:,2);smlz=stand_mid_line(:,3);
% % % stand_mid_line_new=interparc(355,smlx,smly,smlz,'pchip');
% % % [xv,yv,zv]=cal_distance(fx(index_p),fy(index_p),fz(index_p),100);
% % figure(12)
% % hold on
% % % plot3(stand_mid_line_new(:,1), stand_mid_line_new(:,2), stand_mid_line_new(:,3),'b.')
% % plot(fy(index_p),fz(index_p),'b-','Linewidth',2)
% % plot(stand_mid_line_new(:,2), stand_mid_line_new(:,3),'k-','Linewidth',2)
% % plot(xy_intersect(:,1),xy_intersect(:,2),'ro')
% % plot(xy_base(:,1),xy_base(:,2),'bo')
% % for i=1:size(xy_base,1)
% %     line([xy_intersect(i,1),xy_base(i,1)],[xy_intersect(i,2),xy_base(i,2)],'color','green')
% % end
% % % plot(xy_an(:,1),xy_an(:,2),'r-')
% % % plot([xy_intersect(:,1),xy_intersect(:,2)],[xy_base(:,1),xy_base(:,2)])
% % hold off
% % set(gca,'fontname','Arial','fontsize',18,'linewidth',1.5)
% % legend('加工した歯型','標準歯形','fontsize',20)
% % % pbaspect([1 1 1])
% % % daspect([1 1 1])
% % box on;grid on;xlabel('x/mm');ylabel('y/mm')
% % figure (13)
% % hold on
% % plot(xy_base(:,1),dist,'b','linewidth',1.5)
% % pbaspect([1 1 1])
% % grid on
% % box on
% % ylim([0 1.0])
% % hold off
% % xlabel('x/mm')
% % ylabel('Profile Error/mm')
% % set(gca,'fontsize',18,'linewidth',1.5)
% % %% calculate the gear length error
% % figure(14)
% % % [xom,yom,zom]=cone(45,100);
% % % surf(reshape(geare(:,1),5222,509),reshape(geare(:,2),5222,509),reshape(geare(:,3),5222,509))
% % % surf(reshape(gear_f(:,1),5222,509),reshape(gear_f(:,2),5222,509),reshape(gear_f(:,3),5222,509))
% % % shading interp
% % % axis equal
% % 
% % indexm=find(abs(sqrt(geare(:,1).^2+geare(:,2).^2)-abs(geare(:,3)).*tan(deg2rad(45)))<0.05);
% % gear_cx=geare(:,1);gear_cy=geare(:,2);gear_cz=geare(:,3);
% % % gearpi=[gear_cx(indexm),gear_cy(indexm),gear_cz(indexm)];
% % 
% % 
% % hold on
% % % plot3(SGA(:,1),SGA(:,2),SGA(:,3),'b.');
% % plot3(fx(indexm),fy(indexm),fz(indexm),'ro')
% % % surf(xom,yom,zom);shading interp
% % plot3(SGA(:,1),SGA(:,2),SGA(:,3),'b.');
% % axis equal;grid on;view([-1,-1,1])
% % 
% % hold off
% 
