Fbase=zeros(length(F_filtered),3);
Fhf=zeros(length(F_filtered),3);
% Fbase=zeros(length(FRCD_interp),3);
% Fhf=zeros(length(FRCD_interp),3);
for hj=1:3
%% === 用户自行填写或读取的数据 ================================
sampsim  = 20000;                   % 采样率 (Hz)
% sampsim=1/mean(diff(timein));
Ft  = F_filtered(:,hj);         % 原始列向量  (N×1)
Tmid = 12;                   % 要剔除的周期 (s)   ← 你说的 “≈0.75”
f0   = 1/Tmid;                 % 中频中心 ≈1.33 Hz
% ===============================================================

%% 1. 取得超低频基线  (0–0.3 Hz)
fc_base = 12;                                 % 基线截止 (Hz)
dLP  = designfilt('lowpassiir', ...            % 8阶巴特沃斯
        'FilterOrder', 8, ...
        'HalfPowerFrequency', fc_base, ...
        'SampleRate', sampsim);
Fbase(:,hj) = filtfilt(dLP, Ft);                     % 零相位基线

%% 2. 残差 = 中频 + 高频
Fres = Ft - Fbase(:,hj);

%% 3. 设计 1.33 Hz 陷波器   (iirnotch 或 bandstop)
Q      = 20;                                   % 品质因数(越大越窄)
w0     = f0/(sampsim/2);                            % 归一化中心频率
bw     = w0/Q;                                 % 带宽
[bN,aN] = iirnotch(w0, bw);                    % IIR 陷波
Fhf(:,hj)    = filtfilt(bN, aN, Fres);               % 剔掉 1.33 Hz 带

%% 4. 组合：基线 + 高频 = 最终结果
Fout = Fbase + Fhf;

end
%% 5. 可视化对比
t = ((0:numel(Ft)-1)/sampsim)';
figure('Position',[200 80 940 620]);

subplot(4,1,1)
plot(t, Ft,    'Color',[.6 .6 .6]); title('原始信号'); ylabel('F (N)')

subplot(4,1,2)
hold on
plot(t, Fbase(:,1), 'k'); 
plot(t, Fbase(:,2), 'm');
plot(t, Fbase(:,3), 'g');
title('超低频基线 (<0.3 Hz)'); ylabel('F_{base}')

subplot(4,1,3)
% plot(t, Fres,  'm'); hold on
plot(t, Fhf(:,1),   'b'); 
title('残差 vs 剔除中频后的高频');
legend('残差 ','高频'); ylabel('F (N)')

subplot(4,1,4)
plot(t, Fout(:,1),  'r'); title('最终输出 = 基线 + 高频'); xlabel('Time (s)'); ylabel('F_{out}')

linkaxes(findall(gcf,'Type','axes'),'x');    % 同步缩放


T_forceconvex = table( ...
    t, Fbase(:,1), Fbase(:,2), Fbase(:,3), ...
    'VariableNames', {'Time2', 'Fxiso', 'Fyiso', 'Fziso'});
writetable(T_forceconvex,'rcd_force_iso2.csv'); 


% plot iso and sim
T2=readtable('rcd_force_iso.csv');
T1=readtable('rcd_force_sim.csv');
t1=T1.Time1;
t2=T2.Time2;
Fxiso=T2.Fxiso;
Fyiso=T2.Fyiso;
Fziso=T2.Fziso;
Fxsim=T1.Fxsim;
Fysim=T1.Fysim;
Fzsim=T1.Fzsim;

% fit 
[Fxfit]=damped_sinusoid(t2(t2>1.6&t2<4.6),Fxiso(t2>1.6&t2<4.6));
[Fyfit]=damped_sinusoid(t2(t2>1.6&t2<4.6),Fyiso(t2>1.6&t2<4.6));
Fzisor=Fziso(t2>1.6&t2<4.6);

figure
hold on
plot(t1,Fxsim,'b-');
plot(t2-1.638,Fxiso,'r-');
plot(t1,Fysim,'k-');
plot(t2-1.638,Fyiso,'g-');
legend('Fxsim','Fxiso','Fysim','Fyiso')
hold off
xlim([0 3])

figure
hold on
plot(t1,Fxsim,'b-');
plot(t2(t2>1.6&t2<4.6)-1.638,Fxfit,'r-');
plot(t1,Fysim,'k-');
plot(t2(t2>1.6&t2<4.6)-1.638,Fyfit,'g-');
legend('Fxsim','Fxiso','Fysim','Fyiso')
hold off
xlim([0 3])


% figure
% hold on
% plot(t1,Fysim,'b-');
% plot(t2-1.638,Fyiso,'r-');
% hold off
% xlim([0 3])
% title('Fy')
Ftool=[];
pathnum=75;
datainpath=round(length(Fxfit)/pathnum);
thetai=[];
theta0=-90;
for bladeang=1:pathnum
    thetaii=bladeang*36+theta0;
    thetai=[thetai,thetaii];
end
% Fxfitr=Fxfit(t2>1.62&t2<4.6);
for i=1:length(thetai)-1
    % need 3 axis force
    Ftooli=(rotz(thetai(i))*[Fxfit(datainpath*(i-1)+1:datainpath*(i)),...
        Fyfit(datainpath*(i-1)+1:datainpath*(i)),...
        Fzisor(datainpath*(i-1)+1:datainpath*(i))]')';
    Ftool=[Ftool;Ftooli];
end

figure
plot(t2(1:length(Ftool)),abs(Ftool),'b-')


size(t2(t2>1.6&t2<4.6))
size(Ftool)

