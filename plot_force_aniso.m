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

% %% find the phase of base signal,
% %5003-conv-150-1.0
% figure('Name','reconstruction')
% plot(t(t>148.78&t<153.58),[fx(t>148.78&t<153.58) fx(t>152.58&t<157.38)]); 
% legend('original','base');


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
t_lim=t(trang);

samp=2e4;
[freqi,ampi]=fft_for_disp(t_lim,samp,F_filtered(:,2));

% transfer start here
% the angle, deg
thetai=[];
theta0=-90;
% theta0=0;
Ftool=[];

% how many paths
cutterq.rotatespeed = 150*0.10472;% rad/s
work.rotatespeed = 1.0*0.10472; % rad/s
cradle.rotation=[0 deg2rad(18)];
simu.timeres=2*pi/cutterq.rotatespeed;%s
work.degconvex=work.rotatespeed*simu.timeres/10;% one move within 0.1s
pathnum=cradle.rotation(2)/work.degconvex+1;

for bladeang=1:pathnum
    thetaii=bladeang*36+theta0;
    thetai=[thetai,thetaii];
end


% data num in one path
% datainpath=round(length(Ftctotal)/pathnum);
datainpath=round(length(F_filtered)/pathnum);
% transfer
for i=1:length(thetai)
    % need 3 axis force
    Ftooli=(rotz(thetai(i))*[F_filtered(datainpath*(i-1)+1:datainpath*(i),1),...
        F_filtered(datainpath*(i-1)+1:datainpath*(i),2),...
        F_filtered(datainpath*(i-1)+1:datainpath*(i),3)]')';
    Ftool=[Ftool;Ftooli];
end
% for i=1:length(thetai)
%     % need 3 axis force
%     Ftooli=(rotz(thetai(i))*[Fbase(datainpath*(i-1)+1:datainpath*(i),1),...
%         Fbase(datainpath*(i-1)+1:datainpath*(i),2),...
%         Fbase(datainpath*(i-1)+1:datainpath*(i),3)]')';
%     Ftool=[Ftool;Ftooli];
% end
% length(t_lim)
% length(Ftool)

% %% fft
% sampl=1/mean(diff(t_lim));
% F_filtered(:,1)=F_filtered(:,1)-mean(F_filtered(:,1));
% [fex1,ampex1,ampexa1]=fft_for_disp(t_lim,sampl,F_filtered(:,1));
% 
% 
% 
% [fex2,ampex2,ampexa2]=fft_for_disp(t_lim,sampl,F_filtered(:,2));
% 
% %% ifft
% N    = 2*(length(ampex1)-1);     % infer full-length
% 
% % to reconstruct, F_fft should be complex number
% F_reconstructed = ifft(ampexa1);
% 
% for i=1:length(thetai)
%     % need 3 axis force
%     Ftooli=(rotz(thetai(i))*[F_reconstructed(datainpath*(i-1)+1:datainpath*(i),1),...
%         F_filtered(datainpath*(i-1)+1:datainpath*(i),2),...
%         F_filtered(datainpath*(i-1)+1:datainpath*(i),3)]')';
%     Ftool=[Ftool;Ftooli];
% end
% 
% figure;
% plot(t_lim, F_reconstructed);
% xlabel('Time (s)');
% ylabel('Amplitude');
% title('Reconstructed (from one-sided spectrum)');
% 
% 
% figure
% hold on
% plot(fex1, ampex1,'r-','LineWidth',0.75);  % Hz単位で表示
% plot(fex2, ampex2,'b-','LineWidth',0.75);
% hold off
% xlabel('Frequency [Hz]');
% ylabel('Amplitude [\mum]');
% title('FFT of force');
% legend('Fxex','Fyex')
% grid on;
% set(gca,'LineWidth',0.75)
% xlim([0 60])

close all

figure(7)
subplot(2,1,1)
plot(t_lim-149.78,F_filtered(:,1),'r-');
hold on
% plot(t_lim-149.78,F_filtered(:,2),'b-');
% plot(t_lim,F_filtered(:,3),'k-');
xlabel('Time/s')
% ylabel('Measured cutting force/N')
ylabel('F_{XRCD}')
title('rcd signal')
% hold off
% legend('Fx','Fy','Fz')\
legend('Measurement')
ylim([-500,500])
xlim([0 152.58-149.78])
pbaspect([3,1,1])

subplot(2,1,2)% processed data
% plot(t_lim(1:length(Ftool)),Ftool(:,1),'r-');
t_lim0=t_lim-149.78;
plot(t_lim0(1:length(Ftool)),Ftool(:,1),'r-');
hold on
% plot(t(trang),F_filtered(:,2),'b-');
% plot(t(trang),F_filtered(:,3),'k-');
xlabel('Time/s')
% ylabel('Measured cutting force/N')
ylabel('F_{tool}')
title('tool signal')
hold off
% legend('Fx','Fy','Fz')\
legend('Measurement')
ylim([-500,500])
xlim([0 152.58-149.78])
pbaspect([3,1,1])

% %% tool to rcd for check
% FRCD=[];
% Ftc=Ftool(:,1);Ffc=Ftool(:,2);Frc=Ftool(:,3);
% for i=1:length(thetai)
%     FRCDi=(inv(rotz(thetai(i)))*[Ftc(datainpath*(i-1)+1:datainpath*(i)),...
%         Ffc(datainpath*(i-1)+1:datainpath*(i)) Frc(datainpath*(i-1)+1:datainpath*(i))]')';
%     FRCD=[FRCD;FRCDi];
% end
% 
% figure
% subplot(2,1,1)
% plot(t_lim(1:length(Ftool)),FRCD(:,1),'b-');
% ylabel('F_XRCD (N)')
% title('Force at RCD Coordinate')
% pbaspect([3 1 1])
% % subplot(2,1,2)
% % % plot(timein,Ftcin,'b-')
% % % plot(timeout,Ftcout,'r-')
% % plot(max(timein,timeout),Ftctotal*6.26,'b-')
% % title('Force at Tool Coordinate')
% 
% hold off
% pbaspect([3 1 1])
% set(gca,'fontsize',12)
% box on
% ylabel('F_t (N)')
% xlim([0,3])