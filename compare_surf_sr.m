%% This file is to compare real machined surface and simulated surface
clc;
clear;
close all;
% read gear

% fv1 = stlread('./3dscan-gear/am-steel-noht.stl');
fv1 = stlread('./3dscan-gear/con-steel-2.stl');

% real machined shape
[mrx,mry,mrz]=extract_real_machined_shape250611(fv1);
% mrx=reshape(mrgear.x,[],1); mry=reshape(mrgear.y,[],1); mrz=reshape(mrgear.z,[],1);
% [mvx,mvy,mvz]=extract_vericut_shape(fv1);
% [mrx,mry,mrz]=extract_vericut_shape(fv1);
% % matlab shape
load gearfinish20250611-exp.mat
[gearXnn,gearYnn,gearZnn]=extract_machined_shape(gear);
mvx=reshape(gearXnn,[],1);
mvy=reshape(gearYnn,[],1);
mvz=reshape(gearZnn,[],1);
% mrx=reshape(gearXnn,[],1);
% mry=reshape(gearYnn,[],1);
% mrz=reshape(gearZnn,[],1);
% mrgear=extract_real_machined_shape();
% % move to the same height
% zmax1=max(max(mvgear.z));zmax2=max(max(mrgear.z));deltaz=zmax1-zmax2;
% %mrgear.z=mrgear.z+deltaz+0.2;
% mvgear.z=mvgear.z-(deltaz+0.2);
% 
% close all
% figure(1)
% surf(mrgear.x,mrgear.y,mrgear.z,'FaceColor','g', 'FaceAlpha',0.5, 'EdgeColor','none');
% hold on
% surf(mvgear.x,mvgear.y,mvgear.z,'FaceColor','r', 'FaceAlpha',0.9, 'EdgeColor','none');hold off;axis equal
% zlim([-15 0])
% legend('Vericut shape','Tome shape')
close all
figure(1)
plot3(mrx,mry,mrz,'b.');
axis equal
hold on
plot3(mvx,mvy,mvz,'r.');
hold off;axis equal
zlim([-15 0])
legend('Machined shape','Tome shape')

% translate from zero to pitch cone center
M2 = makehgtform('translate',[0 0 -(35-12.46)]);
SGA_1=(M2*[[mvx mvy mvz], ones(size(mvx,1),1)]')';
SGA_1r=(M2*[[mrx mry mrz], ones(size(mrx,1),1)]')';
SGA=SGA_1(1:(end-1), 1:(end-1));
SGAr=SGA_1r(1:(end-1), 1:(end-1));

figure(2)
plot3(SGAr(:,1),SGAr(:,2),SGAr(:,3),'b.');
axis equal
hold on
plot3(SGA(:,1),SGA(:,2),SGA(:,3),'r.');
hold off;axis equal

legend('Machined shape','Tome shape')

% 位相合わせ
% M0 = makehgtform('translate',[-0.0,0.0,0],'zrotate',21.0/180*pi);
M0 = makehgtform('translate',[-0.0,0.0,0],'zrotate',3.0/180*pi);
SGAr_0r=(M0*[SGAr(:,1),SGAr(:,2),SGAr(:,3),...
    ones(size(SGAr,1),1)]')';
SGArint=SGAr_0r(1:(end-1), 1:(end-1));

figure(2)
plot3(SGArint(:,1),SGArint(:,2),SGArint(:,3),'b.');
axis equal
hold on
plot3(SGA(:,1),SGA(:,2),SGA(:,3),'r.');
hold off;axis equal
legend('Machined shape','Tome shape')
zlim([-35,-20])
view(90,15)
%-----------------------------------------20250611 14:27

SGAr=SGAr_0r(1:(end-1), 1:(end-1));
%% rotate to the ground
M3 = makehgtform('yrotate',-0.25*pi);
% M4 = makehgtform('yrotate',-0.26*pi);
M4 = makehgtform('yrotate',-0.25*pi);
% rotate stand gear
SGA_2=(M3*[SGA, ones(size(SGA,1),1)]')';
SGA_2=SGA_2(1:(end-1), 1:(end-1));
SG1=SGA_2(:,1);SG2=SGA_2(:,2);SG3=SGA_2(:,3);
% remove the below plane
indexzmin=find(SG3>-5.5);
SGA=[SG1(indexzmin) SG2(indexzmin) SG3(indexzmin)];

SGA_2r=(M4*[SGAr, ones(size(SGAr,1),1)]')';
SGA_2r=SGA_2r(1:(end-1), 1:(end-1));
SG1r=SGA_2r(:,1);SG2r=SGA_2r(:,2);SG3r=SGA_2r(:,3);
% remove the below plane
indexzmin=find(SG3r>-5.5);
SGAr=[SG1r(indexzmin) SG2r(indexzmin) SG3r(indexzmin)];


figure(3)
plot3(SGA(:,1),SGA(:,2),SGA(:,3),'r.')
axis equal
hold on
plot3(SGAr(:,1),SGAr(:,2),SGAr(:,3),'b.')
box on
hold off
legend('Simulated shape','Machined shape')
% legend('Tome shape','Matlab shape')
ylim([-17,17])


%-----------------------------------------20250611 15:19
% knnsearch?
testknn




% % 3つの歯面
% [SGA_leftx,SGA_bottom,SGA_rightx]=segment_gear(SGA);
% [SGAr_leftx,SGAr_bottom,SGAr_rightx]=segment_gear(SGAr);
% 
% % zrotate to parallel to y axis 
% M1 = makehgtform('zrotate',-35/180*pi);
% SGA_leftx=(M1*[SGA_leftx(:,1),SGA_leftx(:,2),SGA_leftx(:,3),...
%     ones(size(SGA_leftx,1),1)]')';
% SGAr_leftx=(M1*[SGAr_leftx(:,1),SGAr_leftx(:,2),SGAr_leftx(:,3),...
%     ones(size((SGAr_leftx),1),1)]')';
% SGA_rightx=(M1*[SGA_rightx(:,1),SGA_rightx(:,2),SGA_rightx(:,3),...
%     ones(size(SGA_rightx,1),1)]')';
% SGAr_rightx=(M1*[SGAr_rightx(:,1),SGAr_rightx(:,2),SGAr_rightx(:,3),...
%     ones(size((SGAr_rightx),1),1)]')';
% 
% 
% % select range
% xrange=min(SGA_leftx(:,1)):0.1:max(SGA_leftx(:,1));zrange=min(SGA_leftx(:,3)):0.1:max(SGA_leftx(:,3));
% [xv,zv]=meshgrid(xrange,zrange);
% yvv=griddata(SGA_leftx(:,1),SGA_leftx(:,3),SGA_leftx(:,2),xv,zv);
% yvr=griddata(SGAr_leftx(:,1),SGAr_leftx(:,3),SGAr_leftx(:,2),xv,zv);
% 
% xrange2=min(SGA_rightx(:,1)):0.1:max(SGA_rightx(:,1));zrange2=min(SGA_rightx(:,3)):0.1:max(SGA_rightx(:,3));
% [xv2,zv2]=meshgrid(xrange2,zrange2);
% yvv2=griddata(SGA_rightx(:,1),SGA_rightx(:,3),SGA_rightx(:,2),xv2,zv2);
% yvr2=griddata(SGAr_rightx(:,1),SGAr_rightx(:,3),SGAr_rightx(:,2),xv2,zv2);
% 
% figure(6)
% plot3(SGA_rightx(:,1),SGA_rightx(:,3),SGA_rightx(:,2),"b.");hold on
% plot3(SGAr_rightx(:,1),SGAr_rightx(:,3),SGAr_rightx(:,2),"r.");hold off
% axis equal
% 
% % convex and concave 
% figure(7)
% surf(xv,zv,yvr-yvv);shading interp;axis equal;
% caxis([-0.5 0.5]);
% % caxis([0 0.4]);
% % caxis([-0.01 0.01]);
% colormap jet
% view([0,0,1])
% box on
% 
% figure(8)
% surf(xv2,zv2,yvv2-yvr2);shading interp;axis equal;
% caxis([-0.5 0.5]);
% % caxis([-0.02 0.02]);
% colormap jet
% view([0,0,1])
% box on
% % figure(9)
% % surf(xv2,zv2,yvr2,'FaceColor','b','edgecolor','none');hold on;
% % surf(xv2,zv2,yvv2,'FaceColor','r','edgecolor','none');hold off;
% % % shading interp;
% % axis equal;
% % legend('tome shape','vericut shape')
% % % caxis([-0.05 0.05]);
% % caxis([-0.01 0.01]);
% % xlim([28,39])
% % colormap jet
% 
% 
% % figure(10)
% % plot3(SGA_leftx(:,1),SGA_leftx(:,2),SGA_leftx(:,3),'b.');axis equal



















% hold on
% load .\compare\firstcut_curves.mat
% 
% p=cell2mat({down_curve.Position}');m=cell2mat({middle_curve.Position}');n=cell2mat({up_curve.Position}');
% [centerp,radp,v1p,v2p] = circlefit3d(p(1,:),p(2,:),p(3,:));
% [centerm,radm,v1m,v2m] = circlefit3d(m(1,:),m(2,:),m(3,:));
% [centern,radn,v1n,v2n] = circlefit3d(n(1,:),n(2,:),n(3,:));
% 
% for i=1:361,
%     ti = i/180*pi;
%     xp = centerp(:,1)+sin(ti)*radp.*v1p(:,1)+cos(ti)*radp.*v2p(:,1);
%     yp = centerp(:,2)+sin(ti)*radp.*v1p(:,2)+cos(ti)*radp.*v2p(:,2);
%     zp = centerp(:,3)+sin(ti)*radp.*v1p(:,3)+cos(ti)*radp.*v2p(:,3);
%     plot3(xp,yp,zp,'k.');
% %     
% % %     xq = centerq(:,1)+sin(ti)*radq.*v1q(:,1)+cos(ti)*radq.*v2q(:,1);
% % %     yq = centerq(:,2)+sin(ti)*radq.*v1q(:,2)+cos(ti)*radq.*v2q(:,2);
% % %     zq = centerq(:,3)+sin(ti)*radq.*v1q(:,3)+cos(ti)*radq.*v2q(:,3);
% % %     plot3(xq,yq,zq,'k.');
% end
% 
% % xlabel('x')
% % ylabel('y')
% % zlabel('z')
% % axis equal;grid on;rotate3d on;hold off;
% for i=1:361,
%     ti = i/180*pi;
%     xm = centerm(:,1)+sin(ti)*radm.*v1m(:,1)+cos(ti)*radm.*v2m(:,1);
%     ym = centerm(:,2)+sin(ti)*radm.*v1m(:,2)+cos(ti)*radm.*v2m(:,2);
%     zm = centerm(:,3)+sin(ti)*radm.*v1m(:,3)+cos(ti)*radm.*v2m(:,3);
%     plot3(xm,ym,zm,'b.');
% 
% %     xq = centerq(:,1)+sin(ti)*radq.*v1q(:,1)+cos(ti)*radq.*v2q(:,1);
% %     yq = centerq(:,2)+sin(ti)*radq.*v1q(:,2)+cos(ti)*radq.*v2q(:,2);
% %     zq = centerq(:,3)+sin(ti)*radq.*v1q(:,3)+cos(ti)*radq.*v2q(:,3);
% %     plot3(xq,yq,zq,'k.');
% end
% 
% xlabel('x')
% ylabel('y')
% zlabel('z')
% axis equal;grid on;rotate3d on;hold off;

% %%
% x1=mvgear_rot(:,1);y1=mvgear_rot(:,2);z1=mvgear_rot(:,3);
% x2=mrgear_rot(:,1);y2=mrgear_rot(:,2);z2=mrgear_rot(:,3);
% % on the circle
% ind1=find(abs((z1-centerp(3)).^2+(y1-centerp(2)).^2-radp^2+(x1-centerp(1)).^2)<5);
% ind2=find(abs((z2-centerp(3)).^2+(y2-centerp(2)).^2-radp^2+(x2-centerp(1)).^2)<5);
% 
% figure(3)
% plot3(x1(ind1),y1(ind1),z1(ind1),"b-","linewidth",1.5);
% hold on
% % surf(mrgear.x,mrgear.y,mrgear.z,'FaceColor','r', 'FaceAlpha',0.5, 'EdgeColor','none');
% plot3(x2,y2,z2,"r.");
% plot3(x2(ind2),y2(ind2),z2(ind2),"g-","linewidth",1.5);
% hold off;
% % xlim([10 27])
% set(gca,"fontsize",18)
% 
% % above the down circle & below middle circle
% % ind3=find((y1-centerp(2)).^2<radp^2-(x1-centerp(1)).^2 & (y1-centerm(2)).^2>radm^2-(x1-centerm(1)).^2);
% % ind4=find((y2-centerp(2)).^2<radp^2-(x2-centerp(1)).^2 & (y2-centerm(2)).^2>radm^2-(x2-centerm(1)).^2);
% ind3=find((y1-centerp(2)).^2<radp^2-(x1-centerp(1)).^2 & (y1-centern(2)).^2>(radn-1)^2-(x1-centern(1)).^2);
% ind4=find((y2-centerp(2)).^2<radp^2-(x2-centerp(1)).^2 & (y2-centern(2)).^2>(radn-1)^2-(x2-centern(1)).^2);
% figure(4)
% plot3(x1(ind3),y1(ind3),z1(ind3),"r.");
% hold on
% plot3(x2(ind4),y2(ind4),z2(ind4),"g.");
% axis equal;hold off
% 
% % rotate to the ground
% M2=makehgtform('xrotate',1/2*pi);
% 
% mvn=(M2*[x1(ind3),y1(ind3),z1(ind3),...
%     ones(size(x1(ind3),1),1)]')';
% mrn=(M2*[x2(ind4),y2(ind4),z2(ind4),...
%     ones(size(x2(ind4),1),1)]')';
% figure(5)
% plot3(mvn(:,1),mvn(:,2),mvn(:,3),"r.");
% hold on
% plot3(mrn(:,1),mrn(:,2),mrn(:,3),"g.");
% axis equal;hold off
% 
% % concave above z-13.35; convex below z-13.35
% ind7=find(mvn(:,3)>-13.35);ind8=find(mrn(:,3)>-13.35);
% mvn_cc=mvn(ind7,:);mrn_cc=mrn(ind8,:);
% figure(6)
% plot3(mvn_cc(:,1),mvn_cc(:,2),mvn_cc(:,3),"r.");
% hold on
% plot3(mrn_cc(:,1),mrn_cc(:,2),mrn_cc(:,3),"g.");
% axis equal;hold off
% 
% % select range
% xrange=14:0.1:26;yrange=-20:0.1:-13;
% [xv,yv]=meshgrid(xrange,yrange);
% zvv=griddata(mvn_cc(:,1),mvn_cc(:,2),mvn_cc(:,3),xv,yv);
% zvr=griddata(mrn_cc(:,1),mrn_cc(:,2),mrn_cc(:,3),xv,yv);
% 
% figure(7)
% surf(xv,yv,zvv-zvr);shading interp;axis equal;
% caxis([0 0.4]);colormap jet
% view([0,0,-1])
% 
% % concave above z-13.35; convex below z-13.35
% ind9=find(mvn(:,3)<-13.35);ind10=find(mrn(:,3)<-13.35);
% mvn_ccq=mvn(ind9,:);mrn_ccq=mrn(ind10,:);
% figure(8)
% plot3(mvn_ccq(:,1),mvn_ccq(:,2),mvn_ccq(:,3),"r.");
% hold on
% plot3(mrn_ccq(:,1),mrn_ccq(:,2),mrn_ccq(:,3),"g.");xlabel('x')
% axis equal;hold off
% 
% xrangeq=14:0.1:30;yrangeq=-20:0.1:-13;
% [xvq,yvq]=meshgrid(xrangeq,yrangeq);
% zvvq=griddata(mvn_ccq(:,1),mvn_ccq(:,2),mvn_ccq(:,3),xvq,yvq);
% zvrq=griddata(mrn_ccq(:,1),mrn_ccq(:,2),mrn_ccq(:,3),xvq,yvq);
% 
% figure(9)
% surf(xvq,yvq,zvrq-zvvq);shading interp;axis equal;
% caxis([0 0.4]);colormap jet
% view([0,0,-1])


















% % create plane to section profile
% load ./compare/firstcut_section.mat
% 
% sec_small=cell2mat({smallr.Position}')';sec_large=cell2mat({larger.Position}')';
% [abcd_small]=planefit(sec_small);[abcd_large]=planefit(sec_large);% planefit function
% 
% % figure(5)
% % % x = [10 40 40 10]; % Generate data for x vertices
% % % y = [1 1 -1 -1]; % Generate data for y vertices
% % % z = -1/C*(A*x + B*y + D); % Solve for z vertices data
% % % patch(x, y, z);
% 
% % ax+by+cz+d=0
% ind5=find(abs(abcd_small(1)*x1(ind3)+abcd_small(2)*y1(ind3)+abcd_small(3)*z1(ind3)+abcd_small(4))<1e-1);
% ind6=find(abs(abcd_small(1)*x2(ind4)+abcd_small(2)*y2(ind4)+abcd_small(3)*z2(ind4)+abcd_small(4))<1e-1);
% ind6=find(abs(abcd_large(1)*x2(ind4)+abcd_large(2)*y2(ind4)+abcd_large(3)*z2(ind4)+abcd_large(4))<1e-1);
% 
% figure(5)
% plot3(x1(ind5),y1(ind5),z1(ind5),"r.");
% hold on
% plot3(x2(ind6),y2(ind6),z2(ind6),"g.");
% 
% axis equal;

% zlim([10 20]);

% ylim([-16.5 -13.2]);
% surf(mrgear_rotx,mrgear_roty,mrgear_rotz,'FaceColor','g', 'FaceAlpha',0.5, 'EdgeColor','none');
% hold on
% surf(mvgear_rot.x,mvgear_rot.y,mvgear_rot.z,'FaceColor','r', 'FaceAlpha',0.9, 'EdgeColor','none');hold off;axis equal
% zlim([5 20])


