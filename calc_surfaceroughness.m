%% compute surface roughness
load('gear_data_finish.mat')
figure
surf(gear.X,gear.Y,gear.Z);
shading interp
axis equal

% only machined surface
[gear.Xnn,gear.Ynn,gear.Znn]=extract_machined_shape(gear);
[nr,mr]=size(gear.Xnn);

% % remove nan
% gear.Xnn(isnan(gear.Xnn))=[];
% gear.Ynn(isnan(gear.Ynn))=[];
% gear.Znn(isnan(gear.Znn))=[];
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

figure
surf(gear_Xnn,gear_Ynn,gear_Znn,'edgecolor','none');
axis equal

%% segment
% 3つの歯面
[SGA_leftx,SGA_bottom,SGA_rightx]=segment_gear(SGA);
% [SGAr_leftx,SGAr_bottom,SGAr_rightx]=segment_gear(SGAr);

figure
plot3(SGA_leftx(:,1),SGA_leftx(:,2),SGA_leftx(:,3),'b.');axis equal

figure
plot3(SGA_rightx(:,1),SGA_rightx(:,2),SGA_rightx(:,3),'b.');axis equal

% zrotate to parallel to y axis 
M1 = makehgtform('zrotate',-35/180*pi);
SGA_leftx=(M1*[SGA_leftx(:,1),SGA_leftx(:,2),SGA_leftx(:,3),...
    ones(size(SGA_leftx,1),1)]')';
% SGAr_leftx=(M1*[SGAr_leftx(:,1),SGAr_leftx(:,2),SGAr_leftx(:,3),...
%     ones(size((SGAr_leftx),1),1)]')';
SGA_rightx=(M1*[SGA_rightx(:,1),SGA_rightx(:,2),SGA_rightx(:,3),...
    ones(size(SGA_rightx,1),1)]')';
% SGAr_rightx=(M1*[SGAr_rightx(:,1),SGAr_rightx(:,2),SGAr_rightx(:,3),...
%     ones(size((SGAr_rightx),1),1)]')';


% select range
xrange=min(SGA_leftx(:,1)):0.01:max(SGA_leftx(:,1));zrange=min(SGA_leftx(:,3)):0.01:max(SGA_leftx(:,3));
[xv,zv]=meshgrid(xrange,zrange);
yvv=griddata(SGA_leftx(:,1),SGA_leftx(:,3),SGA_leftx(:,2),xv,zv);
% yvr=griddata(SGAr_leftx(:,1),SGAr_leftx(:,3),SGAr_leftx(:,2),xv,zv);
SGA_leftxdense=[reshape(xv,[],1),reshape(zv,[],1),reshape(yvv,[],1)];


xrange2=min(SGA_rightx(:,1)):0.01:max(SGA_rightx(:,1));zrange2=min(SGA_rightx(:,3)):0.01:max(SGA_rightx(:,3));
[xv2,zv2]=meshgrid(xrange2,zrange2);
yvv2=griddata(SGA_rightx(:,1),SGA_rightx(:,3),SGA_rightx(:,2),xv2,zv2);
% yvr2=griddata(SGAr_rightx(:,1),SGAr_rightx(:,3),SGAr_rightx(:,2),xv2,zv2);
SGA_rightxdense=[reshape(xv2,[],1),reshape(zv2,[],1),reshape(yvv2,[],1)];

% figure(5)
% plot3(SGA_leftx(:,1),SGA_leftx(:,3),SGA_leftx(:,2),"b.");hold on
% % plot3(SGAr_rightx(:,1),SGAr_rightx(:,3),SGAr_rightx(:,2),"r.");hold off
% axis equal
% view([0,0,1])
% 
% 
% figure(6)
% plot3(SGA_rightx(:,1),SGA_rightx(:,3),SGA_rightx(:,2),"b.");hold on
% % plot3(SGAr_rightx(:,1),SGAr_rightx(:,3),SGAr_rightx(:,2),"r.");hold off
% axis equal
% view([0,0,1])


% NEAREST-NEIGHBOR SEARCH
% Requires Statistics & Machine Learning Toolbox for knnsearch
IdxL = knnsearch(SGA_leftxdense, [SGA_leftx(:,1),SGA_leftx(:,3),SGA_leftx(:,2)]);
IdxR = knnsearch(SGA_rightxdense, [SGA_rightx(:,1),SGA_rightx(:,3),SGA_rightx(:,2)]);


size(SGA_leftxdense(IdxL,:))
size(SGA_leftx)
%% 4) COMPARE
% left
diffVectorsL = SGA_leftxdense(IdxL,:) - [SGA_leftx(:,1),SGA_leftx(:,3),SGA_leftx(:,2)];   % (42x3)
distancesL   = sqrt(sum(diffVectorsL.^2,2));         % (42x1)

% right
diffVectorsR = SGA_rightxdense(IdxR,:) - [SGA_rightx(:,1),SGA_rightx(:,3),SGA_rightx(:,2)];   % (42x3)
distancesR   = sqrt(sum(diffVectorsR.^2,2));         % (42x1)

% 质因分解
for i = 1:length(IdxR)
    if mod(length(IdxR), i) == 0
        j = length(IdxR) / i;
        fprintf('Possible factor pair: (%d, %d)\n', i, j);
    end
end

distMatrixL=reshape(distancesL,203,145);
distMatrixR=reshape(distancesR,163,109);


% figure
% plot3(SGA_leftx(:,1),SGA_leftx(:,3),distancesL,'r.')

figure
surf(reshape(SGA_leftx(:,1),203,145),reshape(SGA_leftx(:,3),203,145),...
    distMatrixL,'edgecolor','none');
axis equal

figure
surf(reshape(SGA_rightx(:,1),163,109),reshape(SGA_rightx(:,3),163,109),...
    distMatrixR,'edgecolor','none');
axis equal

% % Reshape distances back to 6x7, if desired:
% distMatrixL = reshape(distancesL, [nR, nC]);
% 
% fprintf('\nDistance matrix (6x7) from each coarse point to nearest dense point:\n');
% disp(distMatrixL);
% 
% % right
% diffVectors = SGAr_rightxdense(IdxR,1:3) - SGA_rightx;   % (42x3)
% distancesR   = sqrt(sum(diffVectors.^2,2));         % (42x1)
% 
% 
% % Reshape distances back to 6x7, if desired:
% distMatrixR = reshape(distancesR, [nR, nC]);
% 
% fprintf('\nDistance matrix (6x7) from each coarse point to nearest dense point:\n');
% disp(distMatrixR);



% [nr,mr]=size(gear.X);
% 
% % remove nan
% gear.Xnn(isnan(gear.Xnn))=[];
% gear.Ynn(isnan(gear.Ynn))=[];
% gear.Znn(isnan(gear.Znn))=[];
% 
% xrange=[min(gear.Xnn),max(gear.Xnn)];yrange=[min(gear.Ynn),max(gear.Ynn)];
% xl=linspace(xrange(1),xrange(2),1000);
% yl=linspace(yrange(1),yrange(2),1000);
% zl=gridfit(gear.Xnn,gear.Ynn,gear.Znn,xl,yl);
% % zv=griddata(gear.Xnn,gear.Ynn,gear.Znn,xl,yl);
% 
% figure
% surf(xl,yl,zl,'edgecolor','none');
% axis equal
% 
% figure
% plot3(gear.Xnn,gear.Ynn,gear.Znn,'r.');axis equal;
% [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,-1*rad2deg(machineset.machinerootangle));
% 
% gear_selectY=linspace(-10,10,1000);
% gear_selectZ=linspace(-30,-10,1000);
% xg=gridfit(gear.Y,gear.Z,gear.X,gear_selectY,gear_selectZ);
% 
% surf(gear_selectY,gear_selectZ,xg,'edgecolor','none');axis equal
% % yrange=[-10,10];zrange=[-30,-10];
% 
% gear_selectY=gear.Y(gear.Y<yrange(2)&gear.Y>yrange(1)&gear.Z<zrange(2)&gear.Z>zrange(1)&gear.X>14);
% gear_selectZ=gear.Z(gear.Y<yrange(2)&gear.Y>yrange(1)&gear.Z<zrange(2)&gear.Z>zrange(1)&gear.X>14);
% gear_selectX=gear.X(gear.Y<yrange(2)&gear.Y>yrange(1)&gear.Z<zrange(2)&gear.Z>zrange(1)&gear.X>14);
% 
% figure
% plot3(gear_selectX,gear_selectY,gear_selectZ,'r.')
% axis equal
% 
% % figure
% % surf(gear.Xnn,gear.Ynn,gear.Znn);
% % shading interp
% % axis equal
% 
% 
% % ============================
% % 2. Fit a reference surface
% % ============================
% F=scatteredInterpolant(gear_selectY,gear_selectZ,gear_selectX);
% 
% yv=linspace(yrange(1),yrange(2),length(gear_selectY));
% zv=linspace(zrange(1),zrange(2),length(gear_selectZ));
% 
% xv=F(yv',zv'); %profile z-coordinates

% ============================
% 3. Compute deviations
% ============================
xDeviation = gear_selectX- xv;        % Deviation from reference, z is the original data

% figure
% surf(xv,yv,zDeviation,'edgecolor','none');
% axis equal

figure
plot3(yv,zv,xDeviation,'r.');axis equal






% % ============================
% % 4. Extract micro-profile
% % ============================ 
% % For line-based roughness, pick a cross-sectional slice or a path:
% % Example: extract points along y = constant (or any path).
% % We'll pick a simple slice near y=mean(y).
% ySliceVal = mean(y); 
% tolerance = 0.01;             % y-value tolerance for slicing
% sliceIndices = abs(y - ySliceVal) < tolerance;
% 
% % Extract the x, z deviation for that slice
% xSlice = x(sliceIndices);
% zDevSlice = zDeviation(sliceIndices);
% 
% % Sort by x for convenience
% [xSliceSorted, idxSort] = sort(xSlice);
% zDevSliceSorted = zDevSlice(idxSort);
% 
% % ============================
% % 5. Roughness calculation
% % ============================
% % For a single line (profile), the common roughness parameter is Ra.
% % Ra = mean of absolute profile deviations from mean line
% 
% % 5.1 Compute mean line for the slice
% meanLineVal = mean(zDevSliceSorted);
% 
% % 5.2 Compute Ra (Arithmetic average of absolute deviations)
% Ra = mean(abs(zDevSliceSorted - meanLineVal));
% 
% % 5.3 You can similarly compute Rz, etc.
% Rz = max(zDevSliceSorted) - min(zDevSliceSorted);
% 
% % ============================
% % 6. Display results
% % ============================
% fprintf('Computed Ra: %.5f\n', Ra);
% fprintf('Computed Rz: %.5f\n', Rz);
% 
% % Plot the profile for visualization
% figure;
% plot(xSliceSorted, zDevSliceSorted, 'LineWidth', 1.2);
% xlabel('Position along slice');
% ylabel('Height Deviation');
% title('Micro-profile Deviation');
% grid on;
