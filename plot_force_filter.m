
% ---------------- 用户输入 -----------------
Fs  = 20000;          % 采样率 (Hz) —— 根据你的数据填写
Ft  = Ftoolx(:);% 切向力列向量 (Nx1)
fc  = 50;             % 截止频率 (Hz)：决定"基线"最大允许带宽
sg_frame = 501;       % S‑G 窗长(奇数)，越大基线越平滑
sg_order = 3;         % S‑G 多项式阶数
% ------------------------------------------

%% 1. 设计低通滤波器 (8 阶 Butterworth)
d  = designfilt('lowpassiir', ...
                'FilterOrder', 8, ...
                'HalfPowerFrequency', fc, ...
                'SampleRate', Fs);

%% 2. 取基线并做一次双向零相位滤波
Fbase = filtfilt(d, Ft);

%% 3. S‑G 滑窗再平滑基线 (optional 但推荐)
if mod(sg_frame,2)==0
    sg_frame = sg_frame + 1;   % 必须是奇数
end
Fbase_smooth = sgolayfilt(Fbase, sg_order, sg_frame);

%% 4. 高频残差 & 最终输出
F_HF   = Ft - Fbase;           % 保留原始高频
F_out  = Fbase_smooth + F_HF;  % 平滑后基线 + 原始高频

%% 5. 结果可视化
t = (0:numel(Ft)-1)/Fs;

figure('Position',[200 100 900 520]);
subplot(3,1,1)
plot(t, Ft, 'Color',[0.65 0.65 0.65]); hold on
plot(t, Fbase_smooth, 'k','LineWidth',1.4);
title('原始信号与平滑基线'); ylabel('F (N)')
legend('原始 Ft', '平滑基线');

subplot(3,1,2)
plot(t, F_HF, 'b');
title('高频细节（完全保留）'); ylabel('F_{HF} (N)');

subplot(3,1,3)
plot(t, F_out, 'r');
title('最终输出：平滑基线 + 原高频'); xlabel('Time (s)'); ylabel('F_{out} (N)');
linkaxes(findall(gcf,'Type','axes'),'x');   % 同步缩放
