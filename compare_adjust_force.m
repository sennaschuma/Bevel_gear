function []=compare_adjust_force(t_lim,timein,Ftctotal,Ffctotal,Frctotal,F_filtered)

% 1.1 取两者重叠区间, 建一个公共均匀时间轴 (dt = 1/fs_common)
fs_common = 20000;                     % 选力信号较低者
% t0   = ceil(max(t_lim-t_lim(1), timein)*fs_common)/fs_common;
% tEnd = floor(min(tF(end), tEnc(end))*fs_common)/fs_common;
tVec = (timein(1) : 1/fs_common : timein(end)).';    % 列向量

% 1.2 线性插值到公共时间轴
F_Ru  = interp1(timein  , Ftctotal  , tVec , 'linear');
F_Cu  = interp1(timein  , Ffctotal  , tVec , 'linear');
theta_u = interp1(tEnc, theta, tVec , 'linear');

% Step 2 : 与实测 Ft_meas 做互相关, 找最大相关系数对应的滞后
[c,lags] = xcorr(FRCD , F_filtered , 'coeff');
[~,idx]  = max(c);
lagSam   = lags(idx);       % 整数 “滞后样本数”，正值=FT0落后

% Step 3 : 平移并重算
F_R_shift = circshift(F_R , -lagSam);   % circshift向左=提前
F_C_shift = circshift(F_C , -lagSam);
FT_best   = -F_R_shift.*cos(theta) - F_C_shift.*sin(theta);

% Step 4 : 量化时延与角度偏移
delay_s   = lagSam/fs;                % s
delay_deg = delay_s * rpm * 6;        % 因 1 rot=360°, 60 s=rpm
fprintf('最佳滞后 %d 样本, 即 %.3f ms (≈ %.2f°)\n', ...
         lagSam, delay_s*1e3, delay_deg);
end