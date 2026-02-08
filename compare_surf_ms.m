%% This file is to compare standard surface and simulated surface
clc;
clear;
close all;

%% Read gear
% matlab shape
load gear_data_finish_20250611.mat
[gearXnn,gearYnn,gearZnn]=extract_machined_shape(gear);
% vericut shape
% fv1 = stlread('./cutting_3dmodel/vericut20241123_simu_fast.stl'); % Read stl data
fv1 = stlread('./3dscan-gear/multicondition.stl');
[X,Y,Z]=extract_vericut_shape(fv1);
close all
% traslate up circle center to origin
% M1 = makehgtform('translate',-centerpn,'zrotate',1.01*pi);
% alpha value - transparency
% plot
figure(1)
surf(gearXnn,gearYnn,gearZnn);shading interp;
hold on
% SGA_0=M1*[stand_gear_aligned, ones(size(stand_gear_aligned,1),1)]';
% SGA_t=SGA_0';
% SGA=SGA_t(1:(end-1), 1:(end-1));
% plot3(SGA(:,1),SGA(:,2),SGA(:,3),'b.');
plot3(X,Y,Z,'b.')
axis equal;grid on;view([90,45])
hold off
xlabel('x');ylabel('y');


% %% translate to make the pitch cone apex to origin
% % face width 16,face angle 50.633, pitch diameter...
% M2 = makehgtform('translate',[0 0 -(35-12.46)]);
% SGA_1=(M2*[[X Y Z], ones(size(X,1),1)]')';
% SGA=SGA_1(1:(end-1), 1:(end-1));
% 
% gearXe=reshape(gearXnn,[],1);gearYe=reshape(gearYnn,[],1);gearZe=reshape(gearZnn,[],1);
% geare=(M2*[gearXe,gearYe,gearZe,ones(size(gearXe,1),1)]')';
% figure(2)
% surf(reshape(geare(:,1),5222,509),reshape(geare(:,2),5222,509),reshape(geare(:,3),5222,509))
% shading interp
% axis equal
% % the points on the pitch plane
% indexm=find(geare(:,1).^2+geare(:,2).^2==(geare(:,3).*tan(deg2rad(45))).^2);
% gearpi=geare(indexm);
% 
% hold on
% plot3(SGA(:,1),SGA(:,2),SGA(:,3),'b.'); 
% axis equal;grid on;view([1,1,1])
% 
% hold off
% 
% %% rotate to the ground
% M3 = makehgtform('yrotate',-0.25*pi);
% %rotate machined gear
% gear_f=(M3*[geare(:,1),geare(:,2),geare(:,3),ones(size(geare,1),1)]')';
% % rotate stand gear
% SGA_2=(M3*[SGA, ones(size(SGA,1),1)]')';
% SGA_2=SGA_2(1:(end-1), 1:(end-1));
% SG1=SGA_2(:,1);SG2=SGA_2(:,2);SG3=SGA_2(:,3);
% % remove the below plane
% indexzmin=find(SG3>-5.5);
% SGA=[SG1(indexzmin) SG2(indexzmin) SG3(indexzmin)];
% %plot
% figure(3)
% surf(reshape(gear_f(:,1),5222,509),reshape(gear_f(:,2),5222,509),reshape(gear_f(:,3),5222,509))
% shading interp
% axis equal
% hold on
% plot3(SGA(:,1),SGA(:,2),SGA(:,3),'b.');
% hold off
% legend('Matlab shape','Vericut shape')
% 
% % 3つの歯面
% [SGA_leftx,SGA_bottom,SGA_rightx]=segment_gear(SGA);
% 
% figure(5)
% plot3(SGA_leftx(:,1),SGA_leftx(:,2),SGA_leftx(:,3),'b.');
% hold on
% plot3(SGA_bottom(:,1),SGA_bottom(:,2),SGA_bottom(:,3),'ko');
% plot3(SGA_rightx(:,1),SGA_rightx(:,2),SGA_rightx(:,3),'r.');
% hold off
% axis equal
% legend("Convex flank","Root surface","Convex flank")
% % %% try to remesh
% % 
% % x_range=[35:0.02:45];
% % y_range=[-10:0.01:0];
% % [X_grid,Y_grid]=meshgrid(x_range,y_range);
% % Z_grid_Ideal=griddata(SGA(:,1),SGA(:,2),SGA(:,3),X_grid,Y_grid);
% % figure(8);
% % plot(X_grid(1,:),mean(Z_grid_Ideal),"k")
% % surf(X_grid,Y_grid,Z_grid_Ideal);shading interp;axis equal
% % x_Result=Points_Result.Location(:,1);
% % y_Result=Points_Result.Location(:,2);
% % z_Result=Points_Result.Location(:,3);
% % 
% % Y_grid_Result=griddata(x_Result,z_Result,y_Result,X_grid,Z_grid);
% % hold on;
% % plot(X_grid(1,:),mean(Y_grid_Result),"r")
% % title("compare of the tooth profile")
% % hold off
% % grid on
% % axis equal
% % xlabel('x')
% % 
% % 
% %% calculate the gear height error
% 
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
