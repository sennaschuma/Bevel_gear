% clc
% clear
% close all

% refer to the directory
path="C:/Documents/data_processing/Matlab/force_temperature_plot/data_storage/bevelcut20250529/conv/";% 
filename=path+"generate-5003-sus-conv.csv";

% select range
opts = detectImportOptions(filename);
preview(filename,opts)
opts.SelectedVariableNames = [1:5];


% pick up time range
M=readmatrix(filename,opts);  % read each file


% time
t=M(:,1);
% force
fx=M(:,2);
fy=M(:,3);
fz=M(:,4);
Fa=[fx,fy,fz];

%% plot
% overview
% % raw data
plot(t,Fa(:,1),'r-');
hold on
plot(t,Fa(:,2),'b-');
plot(t,Fa(:,3),'k-');
xlabel('Time/s')
ylabel('Measured cutting force/N')
title('Raw signal')
hold off

%% find the phase of base signal,
% %5003-conv-150-1.0
% figure('Name','reconstruction')
% plot(t(t>98&t<104),[fx(t>98&t<104) fx(t>103&t<109)]); 
% legend('original','base');

% %5003-conv-200-1.0
% figure('Name','reconstruction')
% plot(t(t>83.5&t<90.2),[fx(t>83.5&t<90.2) fx(t>101&t<107.7)]); 
% legend('original','base');

%% cancel the opposite base signal, align the y zero
% original signal+base signal(180 phase)
% F_filtered=Fa(t>98&t<104,:)+Fa(t>103&t<109,:);% 150-1
% F_filtered=Fa(t>85.5&t<88.2,:)+Fa(t>103&t<109,:);% 200-1
F_filtered=Fa(t>85.5&t<88.2,:);
% F_filtered=Fa(t>98&t<104,:);
F_filtered(:,3)=F_filtered(:,3)-88.8;
F_filtered(:,2)=F_filtered(:,2)+92.4;
F_filtered(:,1)=F_filtered(:,1)+13.87;

% cutting time
% trang=t>98&t<104;
trang=t>85.5&t<88.2;
t_lim=t(trang);

samp=2e4;
[freqani,ampani]=fft_for_disp(t_lim,samp,F_filtered(:,2));

% figure
% hold on
% % plot(freqani,ampani,'r-');
% % plot(freqi,ampi,'b-');
% % plot(freqsim,ampsim,'k-');
% hold off
% ylabel('Amp')
% xlabel('Frequency [Hz]')
% xlim([0 200])
% legend('Aniso','Iso','sim')

% %% shift fy
% unittime=length(t_lim)/(t_lim(end)-t_lim(1));% num per second
% 
% shift_range = -0.5:0.01:0.5;% second 
% negSums = zeros(size(shift_range));  % 存储每种角度下的负值总和
% for m=1:length(shift_range)
%     k=shift_range(m);
% lagSam=round(k*unittime);% 样本个数
% Fymea=circshift(F_filtered(:,2),lagSam);


% % overall plot
% subplot(2,1,1)% raw data
% plot(t,Fa(:,1),'r-');
% hold on
% plot(t,Fa(:,2),'b-');
% plot(t,Fa(:,3),'k-');
% xlabel('Time/s')
% ylabel('Measured cutting force/N')
% title('Raw signal')
% hold off
% % xlim([40 50])
% ylim([-1000,1000])

% % subplot(2,1,2)% processed data
% figure
% plot(t(trang),F_filtered(:,1),'r-');
% hold on
% plot(t(trang),F_filtered(:,2),'b-');
% plot(t(trang),F_filtered(:,3),'k-');
% xlabel('Time/s')
% ylabel('Measured cutting force/N')
% title('Processed signal')
% hold off
% legend('Fx','Fy','Fz')
% ylim([-1000,1000])
% xlim([99.66,102.46])
% pbaspect([3,1,1])

% transfer start here
% the angle, deg
thetai=[];
% theta0=-90;
% theta0=-70;
theta0=0;
Ftool=[];

% how many paths
% cutterq.rotatespeed = 150*0.10472;% rad/s
cutterq.rotatespeed = 200*0.10472;% rad/s
work.rotatespeed = 1.0*0.10472; % rad/s
cradle.rotation=[0 deg2rad(18)];
simu.timeres=2*pi/cutterq.rotatespeed;%s
work.degconvex=work.rotatespeed*simu.timeres/10;% one move within 0.1s
pathnum=cradle.rotation(2)/work.degconvex+1;


for bladeang=1:pathnum
    thetaii=bladeang*36+theta0;
    thetai=[thetai,thetaii];
end

length(F_filtered)
length(thetai)
length(datainpath)

% data num in one path
% datainpath=round(length(Ftctotal)/pathnum);
datainpath=round(length(F_filtered)/pathnum)-1;
% transfer
for i=1:length(thetai)
    % need 3 axis force
    Ftooli=(rotz(thetai(i))*[F_filtered(datainpath*(i-1)+1:datainpath*(i),1),...
        F_filtered(datainpath*(i-1)+1:datainpath*(i),2),...
        F_filtered(datainpath*(i-1)+1:datainpath*(i),3)]')';
    Ftool=[Ftool;Ftooli];
end
length(t_lim)
length(Ftool)

%% 沿着基线调整
% idx=find(t_lim>99.67&t_lim<102.45);
tori=t_lim(1:length(Ftool)); Fori=Ftool;
T_period=0.02;
dt=median(diff(t_lim));
win=round(T_period/dt);
% 1) 用移动最小值估计“下包络”
F_low = movmin(Fori, win);

% % 2) 再稍微平滑一下，让基线更平顺（可选）
% F_low = smooth(F_low, 0.05, 'loess');   % 第二个参数是平滑程度，可调

length(F_low)
length(Fori)

% 3) 从原信号中减去下包络
F_new = Fori - F_low;

length(tori)
length(F_new)

a_new = [tori, F_new];
% [up, low] = envelope(Fori, win, 'peak');  % low 就是下包络
% 
% F_new = Fori - low;
% 
% a_new = [tori, F_new];

figure
plot(a_new(:,1),a_new(:,2),'k-');hold on;
% plot(tori,Fori,'r-');hold off
hold off
ylim([0 1000])
% Ftoolx=Ftool(:,1);Ftooly=Ftool(:,2);Ftoolz=Ftool(:,3);
% % negSums(m)= sum(Ftoolx(Ftoolx<0));
% % 
% % end
% % [~,idx]=max(negSums);
% % best_shift = shift_range(idx);
% 
% % plot experiment
% figure
% subplot(2,1,1)
% plot(t_lim-99.68,F_filtered(:,1),'r-');
% hold on
% plot(t_lim-99.68,F_filtered(:,2),'b-');
% plot(t_lim-99.68,F_filtered(:,3),'k-');
% % plot(t_lim,F_filtered(:,3),'k-');
% ylim([-1000,1000])
% % xlim([99.6 102.4])
% xlim([0 3])
% xlabel('Time/s')
% % ylabel('Measured cutting force/N')
% ylabel('F_{XRCD}')
% title('rcd signal')
% hold off
% legend('Fx','Fy','Fz')
% % legend('FRCDX','FRCDY')
% pbaspect([3,1,1])
% 
% subplot(2,1,2)% processed data
% plot(t_lim(1:length(Ftool))-99.68,Ftool(:,1),'r-');
% hold on
% % plot(t_lim(1:length(Ftool))-99.68,Ftool(:,2),'b-');
% % plot(t_lim(1:length(Ftool))-99.68,Ftool(:,3),'k-');
% xlabel('Time/s')
% % ylabel('Measured cutting force/N')
% ylabel('F_{tool}')
% title('tool signal')
% hold off
% legend('Fx','Fy','Fz')
% legend('Measurement')
% ylim([-1000,1000])
% xlim([0 3])
% pbaspect([3,1,1])

