%% measured plunge force
% clc
% clear
% close all

% refer to the directory
path="C:/Documents/data_processing/Matlab/force_temperature_plot/data_storage/bevelcut20250529/noht/";% 
filename=path+"plunge-sus-2re.csv";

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