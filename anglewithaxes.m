function [anglesDeg] = anglewithaxes(v)
% angleWithAxes - 计算向量 v 与 X、Y、Z 轴的夹角（角度制）
%
% 语法：
%   anglesDeg = angleWithAxes(v)
%
% 输入：
%   v   - 3x1 或 1x3 向量
%
% 输出：
%   anglesDeg - 1x3 数组，分别表示与 X、Y、Z 轴的夹角，单位：度

    % 确保 v 是列向量或行向量
    v = v(:).';  % 转为行向量
    
    % 向量的模
    norm_v = norm(v);
    
    % 弧度制
    angle_x = acos(v(1) / norm_v);
    angle_y = acos(v(2) / norm_v);
    angle_z = acos(v(3) / norm_v);
    
    % 转换为度
    anglesDeg = rad2deg([angle_x, angle_y, angle_z]);
end