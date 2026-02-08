%% compute surface roughness
% load('gear_data_finish.mat')
% load('05000-05004-workspeed10-optimizedc.mat')
load('05000-05004-workspeed10-cutspeed100.mat')
% load('05000-05004-workspeed10-cutspeed500.mat')
% load('05000-05004-workspeed1-cutspeed100.mat')
% load('05000-05004-workspeed1-cutspeed230.mat')
% figure
% surf(gear.X,gear.Y,gear.Z);
% shading interp
% axis equal

% only machined surface
[gear.Xnn,gear.Ynn,gear.Znn]=extract_machined_shape(gear);

% figure
% surf(gear.Xnn,gear.Ynn,gear.Znn,'edgecolor','none');
% axis equal
% 
% figure
% surf(cutter.X,cutter.Y,cutter.Z);
% % shading interp
% axis equal

[nr,mr]=size(gear.Xnn);

SGAr=[reshape(gear.Xnn,[],1),reshape(gear.Ynn,[],1),reshape(gear.Znn,[],1)];
%% rotate to the ground
%% translate to make the pitch cone apex to origin
% face width 16,face angle 50.633, pitch diameter...
M2 = makehgtform('translate',[0 0 -(35-12.46)]);

gearXe=reshape(gear.Xnn,[],1);gearYe=reshape(gear.Ynn,[],1);gearZe=reshape(gear.Znn,[],1);
geare=(M2*[gearXe,gearYe,gearZe,ones(size(gearXe,1),1)]')';

M3 = makehgtform('yrotate',-0.25*pi);

SGA_2r=(M3*geare')';
SGA_2r=SGA_2r(:, 1:(end-1));
SG1r=SGA_2r(:,1);SG2r=SGA_2r(:,2);SG3r=SGA_2r(:,3);
SGA=[SG1r,SG2r,SG3r];
%
gear_Xnn=reshape(SG1r,nr,mr);
gear_Ynn=reshape(SG2r,nr,mr);
gear_Znn=reshape(SG3r,nr,mr);

% figure
% surf(gear_Xnn,gear_Ynn,gear_Znn);
% axis equal


% figure
% plot3(SGA(:,1),SGA(:,2),SGA(:,3),'b.');
% axis equal


% 筛选出非nan的行
validIdx=~isnan(SGA(:,3));
SGAv=[SG1r(validIdx),SG2r(validIdx),SG3r(validIdx)];

% no separate
xrange=min(SGAv(:,1)):0.8:max(SGAv(:,1));yrange=min(SGAv(:,2)):0.8:max(SGAv(:,2));
[xv,yv]=meshgrid(xrange,yrange);
zvv=griddata(SGAv(:,1),SGAv(:,2),SGAv(:,3),xv,yv);
% yvr=griddata(SGAr_leftx(:,1),SGAr_leftx(:,3),SGAr_leftx(:,2),xv,zv);
SGA_dense=[reshape(xv,[],1),reshape(yv,[],1),reshape(zvv,[],1)];
% % no separate
% xrange=min(SGA(:,1)):0.01:max(SGA(:,1));yrange=min(SGA(:,2)):0.01:max(SGA(:,2));
% [xv,yv]=meshgrid(xrange,yrange);
% zvv=griddata(SGA(:,1),SGA(:,2),SGA(:,3),xv,yv);
% % yvr=griddata(SGAr_leftx(:,1),SGAr_leftx(:,3),SGAr_leftx(:,2),xv,zv);
% SGA_dense=[reshape(xv,[],1),reshape(yv,[],1),reshape(zvv,[],1)];

% NEAREST-NEIGHBOR SEARCH
% Requires Statistics & Machine Learning Toolbox for knnsearch
Idx = knnsearch(SGA_dense, SGAv);


%% 4) COMPARE
% left
diffVectors = SGAv - SGA_dense(Idx,:);   % (42x3)
% recognize (-) or (+)
signalVal = sign(diffVectors(:,3));
distances  = sqrt(sum(diffVectors.^2,2)).*signalVal;  
% fill nan back
distancesnan=NaN(size(SGA,1),1);
distancesnan(validIdx)=distances;

% % 质因分解
% for i = 1:length(Idx)
%     if mod(length(Idx), i) == 0
%         j = length(Idx) / i;
%         fprintf('Possible factor pair: (%d, %d)\n', i, j);
%     end
% end

distMatrix=reshape(distancesnan,nr,mr);

%% calculate roughness
Sa=mean(abs(distances),'all');
Sap=sprintf('The mean roughness Sa is %d',Sa);

Sz=max(abs(distances))-min(abs(distances));

Sq=sqrt(mean(distances.^2));

% figure
% plot3(SGA_leftx(:,1),SGA_leftx(:,3),distancesL,'r.')

%% visualize
figure
surf(reshape(SGA(:,1),nr,mr),reshape(SGA(:,2),nr,mr),reshape(SGA(:,3),nr,mr),...
    distMatrix,'edgecolor','none');
axis equal
colormap(redblue)
clim([-0.1 0.1])
xlim([30,50])
ylim([-10,12]);
zlim([-5,5])
% xlim([min(SGA(:,1)),max(SGA(:,1))])
% ylim([min(SGA(:,2)),max(SGA(:,2))])
% zlim([min(SGA(:,3)),max(SGA(:,3))])
xlabel('x (mm)');
ylabel('y (mm)');
zlabel('z (mm)');
view([125,50])
grid minor
% axis tight


% %% segment
% % 3つの歯面
% [SGA_leftx,SGA_bottom,SGA_rightx]=segment_gear(SGA);
% % [SGAr_leftx,SGAr_bottom,SGAr_rightx]=segment_gear(SGAr);
% 
% figure
% plot3(SGA_leftx(:,1),SGA_leftx(:,2),SGA_leftx(:,3),'b.');axis equal
% 
% figure
% plot3(SGA_rightx(:,1),SGA_rightx(:,2),SGA_rightx(:,3),'b.');axis equal
% 
% % zrotate to parallel to y axis 
% M1 = makehgtform('zrotate',-35/180*pi);
% SGA_leftx=(M1*[SGA_leftx(:,1),SGA_leftx(:,2),SGA_leftx(:,3),...
%     ones(size(SGA_leftx,1),1)]')';
% % SGAr_leftx=(M1*[SGAr_leftx(:,1),SGAr_leftx(:,2),SGAr_leftx(:,3),...
% %     ones(size((SGAr_leftx),1),1)]')';
% SGA_rightx=(M1*[SGA_rightx(:,1),SGA_rightx(:,2),SGA_rightx(:,3),...
%     ones(size(SGA_rightx,1),1)]')';
% % SGAr_rightx=(M1*[SGAr_rightx(:,1),SGAr_rightx(:,2),SGAr_rightx(:,3),...
% %     ones(size((SGAr_rightx),1),1)]')';
% 
% 
% % select range
% xrange=min(SGA_leftx(:,1)):0.01:max(SGA_leftx(:,1));zrange=min(SGA_leftx(:,3)):0.01:max(SGA_leftx(:,3));
% [xv,zv]=meshgrid(xrange,zrange);
% yvv=griddata(SGA_leftx(:,1),SGA_leftx(:,3),SGA_leftx(:,2),xv,zv);
% % yvr=griddata(SGAr_leftx(:,1),SGAr_leftx(:,3),SGAr_leftx(:,2),xv,zv);
% SGA_leftxdense=[reshape(xv,[],1),reshape(zv,[],1),reshape(yvv,[],1)];
% 
% 
% xrange2=min(SGA_rightx(:,1)):0.01:max(SGA_rightx(:,1));zrange2=min(SGA_rightx(:,3)):0.01:max(SGA_rightx(:,3));
% [xv2,zv2]=meshgrid(xrange2,zrange2);
% yvv2=griddata(SGA_rightx(:,1),SGA_rightx(:,3),SGA_rightx(:,2),xv2,zv2);
% % yvr2=griddata(SGAr_rightx(:,1),SGAr_rightx(:,3),SGAr_rightx(:,2),xv2,zv2);
% SGA_rightxdense=[reshape(xv2,[],1),reshape(zv2,[],1),reshape(yvv2,[],1)];
% 
% % figure(5)
% % plot3(SGA_leftx(:,1),SGA_leftx(:,3),SGA_leftx(:,2),"b.");hold on
% % % plot3(SGAr_rightx(:,1),SGAr_rightx(:,3),SGAr_rightx(:,2),"r.");hold off
% % axis equal
% % view([0,0,1])
% % 
% % 
% % figure(6)
% % plot3(SGA_rightx(:,1),SGA_rightx(:,3),SGA_rightx(:,2),"b.");hold on
% % % plot3(SGAr_rightx(:,1),SGAr_rightx(:,3),SGAr_rightx(:,2),"r.");hold off
% % axis equal
% % view([0,0,1])
% 
% 
% % NEAREST-NEIGHBOR SEARCH
% % Requires Statistics & Machine Learning Toolbox for knnsearch
% IdxL = knnsearch(SGA_leftxdense, [SGA_leftx(:,1),SGA_leftx(:,3),SGA_leftx(:,2)]);
% IdxR = knnsearch(SGA_rightxdense, [SGA_rightx(:,1),SGA_rightx(:,3),SGA_rightx(:,2)]);
% 
% 
% size(SGA_leftxdense(IdxL,:))
% size(SGA_leftx)
% %% 4) COMPARE
% % left
% diffVectorsL = SGA_leftxdense(IdxL,:) - [SGA_leftx(:,1),SGA_leftx(:,3),SGA_leftx(:,2)];   % (42x3)
% distancesL   = sqrt(sum(diffVectorsL.^2,2));         % (42x1)
% 
% % right
% diffVectorsR = SGA_rightxdense(IdxR,:) - [SGA_rightx(:,1),SGA_rightx(:,3),SGA_rightx(:,2)];   % (42x3)
% distancesR   = sqrt(sum(diffVectorsR.^2,2));         % (42x1)
% 
% % 质因分解
% for i = 1:length(IdxR)
%     if mod(length(IdxR), i) == 0
%         j = length(IdxR) / i;
%         fprintf('Possible factor pair: (%d, %d)\n', i, j);
%     end
% end
% 
% distMatrixL=reshape(distancesL,203,145);
% distMatrixR=reshape(distancesR,163,109);
% 
% 
% % figure
% % plot3(SGA_leftx(:,1),SGA_leftx(:,3),distancesL,'r.')
% 
% figure
% surf(reshape(SGA_leftx(:,1),203,145),reshape(SGA_leftx(:,3),203,145),...
%     distMatrixL,'edgecolor','none');
% axis equal
% 
% figure
% surf(reshape(SGA_rightx(:,1),163,109),reshape(SGA_rightx(:,3),163,109),...
%     distMatrixR,'edgecolor','none');
% axis equal