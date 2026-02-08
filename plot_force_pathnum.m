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


%% cancel the opposite base signal, align the y zero
% original signal+base signal(180 phase)
% only fx
% fx_filtered=fx(t>98&t<104,:)+fx(t>103&t<109,:);
F_filtered=Fa(t>98&t<104,:)+Fa(t>103&t<109,:);
F_filtered(:,3)=F_filtered(:,3)-88.8;
F_filtered(:,2)=F_filtered(:,2)+92.4;
F_filtered(:,1)=F_filtered(:,1)+13.87;

% cutting time
trang=t>98&t<104;
t_lim=t(trang);

samp=2e4;
[freqani,ampani]=fft_for_disp(t_lim,samp,F_filtered(:,2));

figure
hold on
plot(freqani,ampani,'r-');
plot(freqi,ampi,'b-');
plot(freqsim,ampsim,'k-');
hold off
ylabel('Amp')
xlabel('Frequency [Hz]')
xlim([0 200])
legend('Aniso','Iso','sim')

% transfer start here
% how many paths
cutterq.rotatespeed = 150*0.10472;% rad/s
work.rotatespeed = 1.0*0.10472; % rad/s
cradle.rotation=[0 deg2rad(18)];
simu.timeres=2*pi/cutterq.rotatespeed;%s
work.degconvex=work.rotatespeed*simu.timeres/10;% one move within 0.1s
% pathnum=cradle.rotation(2)/work.degconvex+1;

pathnum=50:1:90;
err = zeros(length(pathnum),1);
Ftctotal(isnan(Ftctotal),:) = 0;
for d = 1:length(pathnum)
% the angle, deg
thetai=[];
theta0=-90;
% theta0=0;
Ftool=[];
d=41;
for bladeang=1:pathnum(d)
    thetaii=bladeang*36+theta0;
    thetai=[thetai,thetaii];
end

% data num in one path
% datainpath=round(length(Ftctotal)/pathnum);
datainpath=round(length(F_filtered)/pathnum(d));
% transfer
for i=1:length(thetai)-1
    % need 3 axis force
    Ftooli=(rotz(thetai(i))*[F_filtered(datainpath*(i-1)+1:datainpath*(i),1),...
        F_filtered(datainpath*(i-1)+1:datainpath*(i),2),...
        F_filtered(datainpath*(i-1)+1:datainpath*(i),3)]')';
    Ftool=[Ftool;Ftooli];
end
Ftoolx=Ftool(:,1);Ftooly=Ftool(:,2);Ftoolz=Ftool(:,3);
% interp
Ftoolint=interp1(t_lim(1:length(Ftoolx))-99.68,Ftoolx,timein,'linear');
err(d) = rms(Ftctotal - Ftoolint);
end

[~,idx]=min(err(:,1));


length(t_lim)
length(Ftool)

% negSums(m)= sum(Ftoolx(Ftoolx<0));
% 
% end
% [~,idx]=max(negSums);
% best_shift = shift_range(idx);

% plot experiment
figure
subplot(2,1,1)
plot(t_lim-99.68,F_filtered(:,1),'r-');
hold on
plot(t_lim-99.68,F_filtered(:,2),'b-');
plot(t_lim-99.68,F_filtered(:,3),'k-');
% plot(t_lim,F_filtered(:,3),'k-');
ylim([-1000,1000])
% xlim([99.6 102.4])
xlim([0 3])
xlabel('Time/s')
% ylabel('Measured cutting force/N')
ylabel('F_{XRCD}')
title('rcd signal')
hold off
legend('Fx','Fy','Fz')
% legend('FRCDX','FRCDY')
pbaspect([3,1,1])

subplot(2,1,2)% processed data
plot(t_lim(1:length(Ftool))-99.68,Ftool(:,1),'r-');
hold on
% plot(t_lim(1:length(Ftool))-99.68,Ftool(:,2),'b-');
% plot(t_lim(1:length(Ftool))-99.68,Ftool(:,3),'k-');
xlabel('Time/s')
% ylabel('Measured cutting force/N')
ylabel('F_{tool}')
title('tool signal')
hold off
legend('Fx','Fy','Fz')
legend('Measurement')
ylim([-1000,1000])
xlim([0 3])
pbaspect([3,1,1])

Ftoolx(t_lim==99.68+0.5)
F_filtered(t_lim==99.68+0.5,1)
F_filtered(t_lim==99.68+0.5,2)