%% this file is for the coordinate transformation from tool to RCD for simulation
close all
% read simulate files
% T=readtable('force_concave_150x1.0_aniso_runout.csv');
% T=readtable('force_concave_150x1_aniso_runout_90d.csv');
% T=readtable('force_concave_150x1_aniso_runout20250727.csv');
T=readtable('force_concave_150x1_iso_runout.csv');

T.Properties.VariableNames
timein=T.Time1;
timeout=T.Time2;
Ftcin=T.TangentialForceIn;
Ftcout=T.TangentialForceOut;

% in, out together
Ftctotal=T.TangentialForceIn+T.TangentialForceOut;
Ffctotal=T.FeedForceIn+T.FeedForceOut;
Frctotal=T.RadialForceIn+T.RadialForceOut;

% for i=1:360/10
% the angle, deg
thetai=[];
% theta0=-24;%aniso
% theta0=-36;% 20251127
i=26;
theta0=10*i;
FRCD=[];
% how many paths
cutterq.rotatespeed = 150*0.10472;% rad/s
work.rotatespeed = 1.0*0.10472; % rad/s
cradle.rotation=[0 deg2rad(18)];
simu.timeres=2*pi/cutterq.rotatespeed;%s
work.degconvex=work.rotatespeed*simu.timeres/10;% one move within 0.1s
pathnum=cradle.rotation(2)/work.degconvex;

for bladeang=1:pathnum
    % thetaii=bladeang*37.5+theta0;%aniso
    thetaii=bladeang*36.5+theta0;%iso
    thetai=[thetai,thetaii];
end

% NaN 補間（各列に対して）

x = 1:size(Ftctotal, 1);
nan_idx = isnan(Ftctotal);
Ftctotal(nan_idx) = interp1(x(~nan_idx), Ftctotal(~nan_idx), x(nan_idx), 'pchip', 'extrap');
nan_idx = isnan(Frctotal);
Frctotal(nan_idx) = interp1(x(~nan_idx), Frctotal(~nan_idx), x(nan_idx), 'pchip', 'extrap');
nan_idx = isnan(Ffctotal);
Ffctotal(nan_idx) = interp1(x(~nan_idx), Ffctotal(~nan_idx), x(nan_idx), 'pchip', 'extrap');

% data num in one path
datainpath=round(length(Ftctotal)/pathnum);
% transfer
for i=1:length(thetai)
    FRCDi=(inv(rotz(thetai(i)))*[Ftctotal(datainpath*(i-1)+1:datainpath*(i)),...
        Ffctotal(datainpath*(i-1)+1:datainpath*(i)) Frctotal(datainpath*(i-1)+1:datainpath*(i))]')';
    FRCD=[FRCD;FRCDi];
end

% figure
% hold on
% plot(Ftctotal)
% plot(Frctotal)
% plot(Ffctotal)


% % % replace nan to zero
% FRCD(isnan(FRCD)) = 0;
FRCD_interp=FRCD;
% % NaN 補間（各列に対して）
% for i = 1:size(FRCD, 2)
%     x = 1:size(FRCD, 1);
%     nan_idx = isnan(FRCD(:, i));
%     FRCD(nan_idx, i) = interp1(x(~nan_idx), FRCD(~nan_idx, i), x(nan_idx), 'linear', 'extrap');
% end
% 
% % 補間後のデータを保存する場合
% FRCD_interp = FRCD;


% % plot
% figure
% subplot(2,1,1)
% plot(simu.timeforcetotaloutm(1:length(FRCD_interp)),FRCD_interp(:,1),'b-');
% % plot(abs(simu.timeforcetotaloutp(1:length(FRCD_interp))),FRCD_interp(:,1),'b-');
% ylabel('F_XRCD (N)')
% title('Force at RCD Coordinate')
% ylim([-500,500])
% pbaspect([3 1 1])

% subplot(2,1,2)
% % plot(timein,Ftcin,'b-')
% % plot(timeout,Ftcout,'r-')
% % plot(max(timein,timeout),Ftctotal,'b-')
% % plot(abs(simu.timeforcetotaloutp(1:length(Ftctotal))),Ftctotal,'b-')
% plot(simu.timeforcetotaloutm(1:length(FRCD_interp)),FRCD_interp(:,1),'b-');
% title('Force at Tool Coordinate')
% pbaspect([3 1 1])
% set(gca,'fontsize',12)
% box on
% ylabel('F_t (N)')
% xlabel('Time (s)')
% xlim([0,3.0])
% ylim([0,500])

% close all
% compare
figure
hold on
% plot(abs(simu.timeforcetotaloutm(1:length(FRCD_interp))),2.53*FRCD_interp(:,1),'b-');
plot(abs(simu.timeforcetotaloutm(length(FRCD_interp):-1:1)),1.5*FRCD_interp(:,1),'b-');
% plot(t_lim-149.78,F_filtered(:,1),'r-');% aniso
plot(t_lim0,F_filtered(:,1),'r-');% iso
ylabel('F_{XRCD} (N)')
legend('Simulation','Measurement')
xlabel('Time (s)')
xlim([0 2.8])
ylim([-1000,1000])
pbaspect([3,1,1])
box on
hold off
grid minor

% end

figure(4)
hold on
% plot(abs(simu.timeforcetotaloutm(1:length(FRCD_interp))),2.53*FRCD_interp(:,1),'b-');
plot(abs(simu.timeforcetotaloutm(length(FRCD_interp):-1:1)),1.5*FRCD_interp(:,2),'b-');
% plot(t_lim-149.78,F_filtered(:,1),'r-');% aniso
plot(t_lim0,F_filtered(:,2),'r-');% iso
ylabel('F_{YRCD} (N)')
legend('Simulation','Measurement')
xlabel('Time (s)')
xlim([0 2.8])
ylim([-1000,1000])
pbaspect([3,1,1])
box on
hold off
grid minor
% 
figure(5)
hold on
% plot(abs(simu.timeforcetotaloutm(1:length(FRCD_interp))),2.53*FRCD_interp(:,1),'b-');
plot(abs(simu.timeforcetotaloutm(length(FRCD_interp):-1:1)),1.5*FRCD_interp(:,3),'b-');
% plot(t_lim-149.78,F_filtered(:,1),'r-');% aniso
plot(t_lim0,F_filtered(:,3),'r-');% iso
ylabel('F_{ZRCD} (N)')
legend('Simulation','Measurement')
xlabel('Time (s)')
xlim([0 2.8])
ylim([-1000,1000])
pbaspect([3,1,1])
box on
hold off
grid minor
