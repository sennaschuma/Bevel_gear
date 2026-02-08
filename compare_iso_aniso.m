% compare aniso and iso force
T1=readtable('force_concave_150x1_aniso_runout20250727.csv');
T2=readtable('force_concave_150x1_iso_runout20250727.csv');


T1.Properties.VariableNames
timein1=T1.Time1;
timeout1=T1.Time2;
Ftcin1=T1.TangentialForceIn;
Ftcout1=T1.TangentialForceOut;

T2.Properties.VariableNames
timein2=T2.Time1;
timeout2=T2.Time2;
Ftcin2=T2.TangentialForceIn;
Ftcout2=T2.TangentialForceOut;

% in, out together
Ftctotal1=T1.TangentialForceIn+T1.TangentialForceOut;
Ffctotal1=T1.FeedForceIn+T1.FeedForceOut;
Frctotal1=T1.RadialForceIn+T1.RadialForceOut;
x = 1:size(Ftctotal1, 1);
nan_idx = isnan(Ftctotal2);
% Ftctotal1(nan_idx) = interp1(x(~nan_idx), Ftctotal1(~nan_idx), x(nan_idx), 'pchip', 'extrap');
% Ftctotal1(nan_idx) = interp1(x(~nan_idx), Ftctotal1(~nan_idx), x(nan_idx), 'linear');
Ftctotal1(nan_idx) = 0;
% in, out together
Ftctotal2=T2.TangentialForceIn+T2.TangentialForceOut;
Ffctotal2=T2.FeedForceIn+T2.FeedForceOut;
Frctotal2=T2.RadialForceIn+T2.RadialForceOut;
x = 1:size(Ftctotal2, 1);
nan_idx = isnan(Ftctotal2);
% Ftctotal2(nan_idx) = interp1(x(~nan_idx), Ftctotal2(~nan_idx), x(nan_idx), 'pchip', 'extrap');
% Ftctotal2(nan_idx) = interp1(x(~nan_idx), Ftctotal2(~nan_idx), x(nan_idx), 'linear');
Ftctotal2(nan_idx) = 0;
%% fft
sampl=1/mean(diff(timein1));
[fex1,ampex1,ampexa1]=fft_for_disp(timein1,sampl,Ftctotal1/max(Ftctotal1));
[fex2,ampex2,ampexa2]=fft_for_disp(timein2,sampl,Ftctotal2/max(Ftctotal2));


% normalized
figure
plot(abs(timein1(end:-1:1)),Ftctotal1/max(Ftctotal1),'LineWidth',0.75)
hold on
plot(abs(timein2(end:-1:1)),Ftctotal2/max(Ftctotal2),'LineWidth',0.75)
hold off
pbaspect([2,1,1])
legend('Aniso','Iso')

% xlim([0.6885 0.699])
% ylim([0 0.7])
xlim([0.167 0.176])
ylim([0.3 1])
xlabel('Time (s)')
ylabel('Normalized Ftc (N)')
set(gca,'linewidth',0.75)

% figure
% plot(fex1,ampex1,'r-')
% hold on
% plot(fex2,ampex2,'b-')
% hold off