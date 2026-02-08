%% conv force
% refer to the directory, conv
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


%% cancel the opposite base signal, align the y zero
% original signal+base signal(180 phase)
% only fx
% fx_filtered=fx(t>98&t<104,:)+fx(t>103&t<109,:);
F_filtered=Fa(t>98&t<104,:)+Fa(t>103&t<109,:);
% F_filtered=Fa(t>98&t<104,:);
F_filtered(:,3)=F_filtered(:,3)-88.8;
F_filtered(:,2)=F_filtered(:,2)+92.4;
F_filtered(:,1)=F_filtered(:,1)+13.87;

% cutting time
trang=t>98&t<104;
t_lim1=t(trang)-99.68;

F_iso=F_filtered;

%% aniso force
path="C:/Documents/data_processing/Matlab/force_temperature_plot/data_storage/bevelcut20250529/noht/";% 
filename=path+"generate-sus-5003-time.csv";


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
% plot(t,Fa(:,2),'b-');
% plot(t,Fa(:,3),'k-');
xlabel('Time/s')
ylabel('Measured cutting force/N')
title('Raw signal')
hold off


%% cancel the opposite base signal, align the y zero
% original signal+base signal(180 phase)
% only fx
% fx_filtered=fx(t>148.78&t<153.58,:)+fx(t>152.58&t<157.38,:);
F_filtered=Fa(t>148.78&t<153.58,:)+Fa(t>152.58&t<157.38,:);
% F_filtered=Fa(t>148.78&t<153.58,:);
F_filtered(:,3)=F_filtered(:,3)-83.7;
F_filtered(:,2)=F_filtered(:,2)-17.5;
F_filtered(:,1)=F_filtered(:,1)-37.8;

trang = t>148.78&t<153.58;
t_lim2=t(trang)-149.78;

F_aniso=F_filtered;

close all

figure

plot(t_lim2,F_aniso(:,1)/max(F_aniso(:,1))+0.1,'color',[0.7,0.3,0.9],'LineWidth',0.75)
hold on
% plot(t_lim1-0.0913-0.00135,F_iso(:,1)/max(F_iso(:,1)),'LineWidth',0.75)
% plot(t_lim1-0.0034,F_iso(:,1)/max(F_iso(:,1)),'color','b','LineWidth',0.75)
plot(t_lim1-0.0454-0.0038,F_iso(:,1)/max(F_iso(:,1)),'color','b','LineWidth',0.75)
hold off
pbaspect([2,1,1])
legend('Aniso','Iso')
% xlim([0.0655 0.0825])
% xticks([0.068 0.0715 0.075  0.0785  0.082 ]);
% ylim([0.3 1])
xlim([0.2 0.4])
xlabel('Time (s)')
ylabel('Normalized Ftc (N)')
set(gca,'linewidth',0.75)