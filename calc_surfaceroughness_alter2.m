%% compute surface roughness
% load('gear_data_finish.mat')
% load('05000-05004-workspeed10-optimizedc.mat')
% load('05000-05004-workspeed10-cutspeed100.mat')
% load('05000-05004-workspeed10-cutspeed500.mat')
% load('05000-05004-workspeed1-cutspeed100.mat')
% load('05000-05004-workspeed1-cutspeed230.mat')
% figure
% surf(gear.X,gear.Y,gear.Z);
% shading interp
% axis equal

% the most smooth surface as standard surface
% load('high-resolution-surface-1-1000.mat')
load('high-resolution-surf1000-1-36deg.mat')

gear_sta=gear;
% [gear_sta.X,gear_sta.Y,gear_sta.Z]=mroty(gear_sta.X,gear_sta.Y,gear_sta.Z,-1*rad2deg(machineset.machinerootangle));

% current gear
% load('surf10-200.mat')
% load('surf200-10-20250711.mat')
load('surf200-10-runout.mat')
% load('surf-150-1-36deg.mat')
% load('surf-150-1-36deg-norunout.mat')
% load('surf-150-1-36deg-theta04.mat')

% [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,-1*rad2deg(machineset.machinerootangle));

[nr,mr]=size(gear.X);

% left
diffVectors = [reshape(gear.X,[],1),reshape(gear.Y,[],1),reshape(gear.Z,[],1)] ...
    - [reshape(gear_sta.X,[],1),reshape(gear_sta.Y,[],1),reshape(gear_sta.Z,[],1)];   % (42x3)
% Idx=~isnan(diffVectors)

% distances=gear.Y-gear_sta.Y;

% recognize (-) or (+)
signalVal = sign(diffVectors(:,2));
distances2  = sqrt(sum(diffVectors.^2,2)).*signalVal; 
distmatrix = reshape(distances2,nr,mr);


% figure
% surf(gear_sta.X,gear_sta.Y,gear_sta.Z,distmatrix,"EdgeColor","none");
% axis equal
% clim([-0.01,0.01])

% only machined surface
[gear.Xnn,gear.Ynn,gear.Znn]=extract_machined_shape(gear_sta);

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

%
validIdx=~isnan(gear_Xnn);
gx=reshape(gear_Xnn,[],1);gy=reshape(gear_Ynn,[],1);gz=reshape(gear_Znn,[],1);
distv=distmatrix(validIdx);

%
figure
surf(gear_Xnn,gear_Ynn,gear_Znn,distmatrix,'EdgeColor','none');
axis equal
% clim([-0.02,0.02])
xlim([30,50])
ylim([-10,12]);
zlim([-5,5]);
xlabel('x (mm)');
ylabel('y (mm)');
zlabel('z (mm)');
view([125,50]);
colorbar
grid minor
set(gca,'fontsize',14,'fontname','arial')

figure
surf(gear_Xnn,gear_Ynn,gear_Znn,'EdgeColor','none');
axis equal
% clim([-0.02,0.02])
xlim([30,50])
ylim([-10,12]);
zlim([-5,5]);
xlabel('x (mm)');
ylabel('y (mm)');
zlabel('z (mm)');
view([125,50]);
colorbar
grid minor
set(gca,'fontsize',14,'fontname','arial')

% z=0?
mask=abs(gear_Znn-0)<1e-2;

% 2 points
p1=[33,-5,0];p2=[49,6,0];

% splitline=(p1(2)-p2(2))/(p1(1)-p2(1))*(x-p1(1))+p1(2);

maskabove=gear_Ynn>(p1(2)-p2(2))/(p1(1)-p2(1))*(gear_Xnn-p1(1))+p1(2);
maskbelow=gear_Ynn<(p1(2)-p2(2))/(p1(1)-p2(1))*(gear_Xnn-p1(1))+p1(2);

gla=[gear_Xnn(mask&maskabove) gear_Ynn(mask&maskabove) gear_Znn(mask&maskabove)];
glb=[gear_Xnn(mask&maskbelow) gear_Ynn(mask&maskbelow) gear_Znn(mask&maskbelow)];
gladist=distmatrix(mask&maskabove);
glbdist=distmatrix(mask&maskbelow);

% cumulative length
dpa=diff(gla,1,1);dista=sqrt(sum(dpa.^2,2));
dpb=diff(glb,1,1);distb=sqrt(sum(dpb.^2,2));
xdist=[0;cumsum(dista)];
xdist2=[0;cumsum(distb)];

figure
% plot3(gla(:,1),gla(:,2),gla(:,3),'b.');
plot(xdist,gladist,'r-');
axis tight
xlabel('x[mm]')
ylabel('y[um]')

figure
plot(xdist2,glbdist,'r-');
axis tight
xlabel('x[mm]')
ylabel('y[um]')

figure
plot(xdist(xdist>5&xdist<15),gladist(xdist>5&xdist<15))
axis tight;
%% fft
% rh, rh(1)-time or distance, rh(2)-height
rhsim=[xdist(xdist>5&xdist<15),gladist(xdist>5&xdist<15)];
[ps1,fs1]=fftrough(rhsim);

figure
hold on
plot(fs1, ps1,'r-','LineWidth',0.75);  % Hz単位で表示
hold off
xlabel('Frequency [cycles per mm]');
ylabel('Amplitude [\mum]');
% xlim([0 3])
% ylim([0 1.5])
title('FFT of Surface Roughness');
% legend('AM-0.5vg','Con-0.5vg','Con-1.0vg')
grid on;
set(gca,'LineWidth',0.75)
pbaspect([4,1,1])
box on

% figure
% hold on
% surf(gear.Xnn,gear.Ynn,gear.Znn,'EdgeColor','none','FaceColor','r');
% surf(gear.Xnnn,gear.Ynnn,gear.Znnn,'EdgeColor','none','FaceColor','b');
% legend('standard','current')
% hold off
% axis equal
