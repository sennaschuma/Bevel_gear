clc
clear
close all

% データ例（適宜置き換えてください）
% convex-1,concave-1,convex-0.5,concave-0.5
data = [1.247 1.3947 ; 0.5256 1.0075 ;... 
    0.4774 0.45971 ; 0.3579 0.28212 ];

% 棒グラフの描画
figure;
h = bar(data, 'grouped');

n = length(h); % 6 个点
n=3;
hue_values = linspace(0, 0.8, n); % 绿色 (1/3) -> 紫色 (5/6) 在 HSV 颜色空间
colors = hsv2rgb([hue_values(:), ones(n,1), ones(n,1)]); % 转换到 RGB
colors = colors(1:2,:);
% 外枠のみ表示（中を白抜きにする）
for i = 1:length(h)
    h(i).FaceColor = colors(i,:); % 中を塗らない
    h(i).EdgeColor = 'k'; % 青系の線色（必要に応じて変更）
    h(i).LineWidth = 0.75;
end

% 背景と枠の調整
% set(gca, 'Color', 'k');              % 背景を黒に
% set(gcf, 'Color', 'k');              % figure背景も黒に
ax = gca;
ax.LineWidth=0.75;
% 枠線を囲む
box on;

% 凡例（必要に応じて）
legend({'Experiment','Simulation'});
pbaspect([3,1,1])
% legend off

% タイトル・ラベル（オプション）
title('Ra roughness');
xlabel('Case number (-)');
ylabel('Ra (\mum)');
