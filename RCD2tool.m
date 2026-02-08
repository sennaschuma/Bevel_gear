%% this file is for the coordinate transformation from RCD to tool
% read simulate files
% T=readtable('force_convex_150x1.0_aniso_runout.csv');
% T=readtable('force_convex_150x1.0_aniso_runout20250727.csv');
% T=readtable('force_convex_150x1.0_iso_runout.csv');
% T=readtable('force_concave_150x1_iso_runout.csv');
T=readtable('force_convex_200x10_iso.csv');

T.Properties.VariableNames
timein=T.Time1;
timeout=T.Time2;
Ftcin=T.TangentialForceIn;
Ftcout=T.TangentialForceOut;

% in, out together
Ftctotal=T.TangentialForceIn+T.TangentialForceOut;
Ffctotal=T.FeedForceIn+T.FeedForceOut;
Frctotal=T.RadialForceIn+T.RadialForceOut;

figure
hold on
plot(timein,4.0*Ftctotal,'b-');
% plot(abs(simu.timeforcetotaloutp(1:length(Ftctotal))),4.0*Ftctotal(:,2),'b-');
ylabel('F_{tc} (N)')
% legend('Simulation')
xlabel('Time (s)')
% xlim([0 2.8])
% ylim([-500 500])
% ylim([-1000 1000])
pbaspect([3,1,1])
box on
hold off
grid minor

% for i=1:360/10
% the angle, deg
thetai=[];
% theta0=i*10;
theta0=5;
% theta0=-90;% aniso
FRCD=[];
% how many paths
cutterq.rotatespeed = 150*0.10472;% rad/s
work.rotatespeed = 1.0*0.10472; % rad/s
cradle.rotation=[0 deg2rad(18)];
simu.timeres=2*pi/cutterq.rotatespeed;%s
work.degconvex=work.rotatespeed*simu.timeres/10;% one move within 0.1s
pathnum=cradle.rotation(2)/work.degconvex;

for bladeang=1:pathnum
    thetaii=bladeang*37+theta0;
    thetai=[thetai,thetaii];
end

Ftctotal(isnan(Ftctotal))=0;
Ffctotal(isnan(Ffctotal))=0;
Frctotal(isnan(Frctotal))=0;
% data num in one path
datainpath=round(length(Ftctotal)/pathnum);
% transfer
for i=1:length(thetai)
    FRCDi=(inv(rotz(thetai(i)))*[Ftctotal(datainpath*(i-1)+1:datainpath*(i)),...
        Ffctotal(datainpath*(i-1)+1:datainpath*(i)) Frctotal(datainpath*(i-1)+1:datainpath*(i))]')';
    FRCD=[FRCD;FRCDi];
end

% replace nan to zero
FRCD(isnan(FRCD)) = 0;
% NaN 補間（各列に対して）
for i = 1:size(FRCD, 2)
    x = 1:size(FRCD, 1);
    nan_idx = isnan(FRCD(:, i));
    FRCD(nan_idx, i) = interp1(x(~nan_idx), FRCD(~nan_idx, i), x(nan_idx), 'linear', 'extrap');
end
% 
% % 補間後のデータを保存する場合
% FRCD_interp = FRCD;

% sampsim=1/mean(diff(timein));
% [freqsim,ampsim]=fft_for_disp(timein(1:length(FRCD_interp)),sampsim,FRCD_interp(:,1));

% plot simulation
% figure
% subplot(2,1,1)
% plot(timein(1:length(FRCD_interp)),FRCD_interp(:,1)*6.26,'r-');
% hold on
% plot(timein(1:length(FRCD_interp)),FRCD_interp(:,2)*6.26,'b-');
% plot(timein(1:length(FRCD_interp)),FRCD_interp(:,3)*6.26,'k-');
% ylabel('F_XRCD (N)')
% title('Force at RCD Coordinate')
% pbaspect([3 1 1])
% legend('Fx','Fy','Fz')
% subplot(2,1,2)
% % plot(timein,Ftcin,'b-')
% % plot(timeout,Ftcout,'r-')
% hold on
% plot(max(timein,timeout),Ftctotal*6.26,'r-')
% plot(max(timein,timeout),Ffctotal*6.26,'b-')
% plot(max(timein,timeout),Frctotal*6.26,'k-')
% title('Force at Tool Coordinate')
% legend('Fx','Fy','Fz')
% hold off
% pbaspect([3 1 1])
% set(gca,'fontsize',12)
% box on
% ylabel('F_t (N)')
% xlim([0,3])


% compare
figure
hold on
% plot(abs(simu.timeforcetotaloutp(1:length(FRCD))),1.53*FRCD(:,1),'b-');
% plot(t_lim0+0.023,F_filtered(:,1),'r-');% convex of aniso
plot(abs(simu.timeforcetotaloutp(1:length(FRCD))),4.0*FRCD(:,1),'b-');
plot(t_lim-min(t_lim),F_filtered(:,1),'r-');
ylabel('F_{XRCD} (N)')
legend('Simulation','Measurement')
xlabel('Time (s)')
xlim([0 2.8])
% ylim([-500 500])
ylim([-1000 1000])
pbaspect([3,1,1])
box on
hold off
grid minor

figure
hold on
% plot(abs(simu.timeforcetotaloutp(1:length(FRCD))),1.53*FRCD(:,1),'b-');
% plot(t_lim0+0.023,F_filtered(:,1),'r-');% convex of aniso
plot(abs(simu.timeforcetotaloutp(1:length(FRCD))),4.0*FRCD(:,2),'b-');
plot(t_lim-min(t_lim),F_filtered(:,2),'r-');
ylabel('F_{YRCD} (N)')
legend('Simulation','Measurement')
xlabel('Time (s)')
xlim([0 2.8])
% ylim([-500 500])
ylim([-1000 1000])
pbaspect([3,1,1])
box on
hold off
grid minor


figure
hold on
% plot(abs(simu.timeforcetotaloutp(1:length(FRCD))),1.53*FRCD(:,1),'b-');
% plot(t_lim0+0.023,F_filtered(:,1),'r-');% convex of aniso
plot(abs(simu.timeforcetotaloutp(1:length(FRCD))),4.0*FRCD(:,3),'b-');
plot(t_lim-min(t_lim),F_filtered(:,3),'r-');
ylabel('F_{ZRCD} (N)')
legend('Simulation','Measurement')
xlabel('Time (s)')
xlim([0 2.8])
% ylim([-500 500])
ylim([-1000 1000])
pbaspect([3,1,1])
box on
hold off
grid minor

% end
% size(FRCD_interp)
% 
% size(simu.timeforcetotaloutp)
% 
% size(Ftctotal)

% figure
% plot(Ftctotal)
% hold on
% plot(Frctotal)
% plot(Ffctotal)
% hold off
% 
% 
% figure
% plot(FRCD)
