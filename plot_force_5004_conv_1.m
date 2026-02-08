% clc
% clear
% close all

% refer to the directory
path="C:/Documents/data_processing/Matlab/force_temperature_plot/data_storage/bevelcut20250529/conv/";% 
filename=path+"generate-5004-sus-conv.csv";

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
% raw data
figure
plot(t,Fa(:,1),'r-');
hold on
plot(t,Fa(:,2),'b-');
plot(t,Fa(:,3),'k-');
xlabel('Time/s')
ylabel('Measured cutting force/N')
title('Raw signal')
hold off

%% find the phase of base signal,
%5004-conv-150-1.0
% figure('Name','reconstruction')
% plot(t(t>98&t<104),[fx(t>98&t<104) fx(t>102.992&t<108.992)]); 
% legend('original','base');


%% cancel the opposite base signal, align the y zero
% original signal+base signal(180 phase)
% only fx
F_filtered=Fa(t>98&t<104,:)+Fa(t>102.992&t<108.992,:);
F_filtered(:,1)=F_filtered(:,1)-33;
F_filtered(:,3)=F_filtered(:,3)-40;


trang=t>98&t<104;
figure
% plot(t(trang),F_filtered(:,1),'r-');
hold on
plot(t(trang),F_filtered(:,2),'b-');
% plot(t(trang),F_filtered(:,3),'k-');
xlabel('Time/s')
ylabel('Measured cutting force/N')
title('Processed signal')
hold off
% legend('Fx','Fy','Fz')
ylim([-500,500])
xlim([99.55,102.30])
pbaspect([3,1,1])

t_lim0=t(trang)-99.55;

RCD2tool2;

% subplot(2,2,2)
% plot(t,ten,'r-');
% xlabel('Time/s')
% ylabel('Measured temperature/\circC')
% title('Signal at position 2')
% % xlim([5.73 5.75])
% xlim([5.433 5.453])
% ylim([0,200])
% 
% subplot(2,2,3)
% plot(t,ten,'r-');
% xlabel('Time/s')
% ylabel('Measured temperature/\circC')
% title('Signal at position 1')
% % xlim([5.73 5.75])
% xlim([5.850 5.870])
% ylim([0,200])