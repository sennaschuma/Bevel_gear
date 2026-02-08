clc
clear
close all

% refer to the directory
path="C:/Documents/data_processing/Matlab/force_temperature_plot/data_storage/bevelcut20250529/noht/";% 
filename=path+"generate-sus-5003-time.csv";
% filename=path+"generate-sus-5004-time.csv";

% select range
opts = detectImportOptions(filename);
opts.SelectedVariableNames = [1:5];


% pick up time range
M=readmatrix(filename);  % read each file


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
plot(t,Fa(:,1),'r-');
hold on
plot(t,Fa(:,2),'b-');
plot(t,Fa(:,3),'k-');
xlabel('Time/s')
ylabel('Measured cutting force/N')
title('Raw signal')
hold off

%% find the phase of base signal,
%5003-noht-200,0.5
figure('Name','reconstruction')
plot(t(t>40.5&t<48),[fx(t>40.5&t<48) fx(t>33.15&t<40.65)]); 
legend('original','reconstructed');


% 5004-noht-200,0.5
% figure('Name','reconstruction')
% % plot(t(t>53&t<60.5),[fx(t>53&t<60.5) fx(t>33.35&t<40.85)]); 
% plot(t(t>53&t<60.5),[fy(t>53&t<60.5) fy(t>33.35&t<40.85)]); 

% % Verify reconstruction
% figure('Name','reconstruction')
% plot(t(t>40.5&t<48),[fx(t>40.5&t<48) f_filtered]); 
% legend('original','reconstructed');
% % ylim([0 800])

%% cancel the opposite base signal, align the y zero
% 5003-noht-200,0.5
F_filtered=Fa(t>40.5&t<48,:)+Fa(t>33.15&t<40.65,:);
F_filtered(:,3)=F_filtered(:,3)-63.7;
F_filtered(:,2)=F_filtered(:,2)-12;
F_filtered(:,1)=F_filtered(:,1)-29.8;
trang=t>40.5&t<48;

% % 5004-noht-200,0.5
% F_filtered=Fa(t>53&t<60.5,:)+Fa(t>33.343&t<40.843,:);
% F_filtered(:,3)=F_filtered(:,3)-46.5;
% F_filtered(:,2)=F_filtered(:,2)+37.8;
% F_filtered(:,1)=F_filtered(:,1)-29.8;
% trang=t>53&t<60.5;






% overall plot
subplot(2,1,1)% raw data
plot(t,Fa(:,1),'r-');
hold on
plot(t,Fa(:,2),'b-');
plot(t,Fa(:,3),'k-');
xlabel('Time/s')
ylabel('Measured cutting force/N')
title('Raw signal')
hold off
% xlim([40 50])
ylim([-400,400])

subplot(2,1,2)% processed data
plot(t(trang),F_filtered(:,1),'r-');
hold on
plot(t(trang),F_filtered(:,2),'b-');
plot(t(trang),F_filtered(:,3),'k-');
xlabel('Time/s')
ylabel('Measured cutting force/N')
title('Processed signal')
hold off
legend('Fx','Fy','Fz')
ylim([-400,400])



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