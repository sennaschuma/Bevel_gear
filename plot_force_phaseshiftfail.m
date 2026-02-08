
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

% transfer start here
shift_range=-90:0.5:90;
sgns=[-1 1];
err = zeros(length(shift_range), length(sgns));
Ftctotal(isnan(Ftctotal),:) = 0;
for j = 1:length(sgns)
   for d = 1:length(shift_range)
       d=354;j=1;
theta0=shift_range(d);
Ftool=[];
thetai=[];
% how many paths
cutterq.rotatespeed = 150*0.10472;% rad/s
work.rotatespeed = 1.0*0.10472; % rad/s
cradle.rotation=[0 deg2rad(18)];
simu.timeres=2*pi/cutterq.rotatespeed;%s
work.degconvex=work.rotatespeed*simu.timeres/10;% one move within 0.1s
pathnum=cradle.rotation(2)/work.degconvex;

for bladeang=1:pathnum
    thetaii=bladeang*36+theta0;
    thetai=[thetai,thetaii];
end

% data num in one path
% datainpath=round(length(Ftctotal)/pathnum);
datainpath=round(length(F_filtered)/pathnum(d));
% transfer
for i=1:length(thetai)
    % need 3 axis force
    Ftooli=sgns(j)*(rotz(thetai(i))*[F_filtered(datainpath*(i-1)+1:datainpath*(i),1),...
        F_filtered(datainpath*(i-1)+1:datainpath*(i),2),...
        F_filtered(datainpath*(i-1)+1:datainpath*(i),3)]')';
    Ftool=[Ftool;Ftooli];
end
Ftoolx=Ftool(:,1);
% interp
Ftoolint=interp1(t_lim(1:length(Ftoolx))-99.68,Ftoolx,timein,'linear');
err(d,j) = rms(Ftctotal - Ftoolint);
   end
end
length(t_lim)
length(Ftool)

[~,idx]=min(err);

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
plot(t_lim(1:length(Ftool))-99.68,Ftool(:,2),'b-');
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
