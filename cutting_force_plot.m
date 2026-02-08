clc
clear 
close all
% import data
% F100_1=readmatrix('force_convex_100x1.csv');
% F200_1=readmatrix('force_convex_200x1.csv');
% F500_1=readmatrix('force_convex_500x1.csv');
% F100_10=readmatrix('force_convex_100x10.csv');
% F200_10=readmatrix('force_convex_200x10.csv');
% F500_10=readmatrix('force_convex_500x10.csv');


n=6;
left=[linspace(0,0,n/2)', linspace(0,1,n/2)', linspace(1,1,n/2)'];  % 蓝到青
right=[linspace(1,1,n/2)', linspace(0.5,0,n/2)', linspace(0,0,n/2)'];  % 橙到红
% linecolor=[left;right];
linecolor = [
    0.0,     0.48, 0.76;   % Blue
    0.90,    0.32, 0.00;   % Orange
    0.98,    0.75, 0.18;   % Yellow/Gold
    0.48,    0.12, 0.64;   % Purple
    0.41,    0.62, 0.22;   % Green
    0.31,    0.76, 0.97    % Cyan
];

figure
hold on

% a=plot(rad2deg(F100_1(:,1)),F100_1(:,2),'LineWidth', 1, 'Color', linecolor(1,:));
% plot(rad2deg(F100_1(:,5)),F100_1(:,6),'LineWidth', 1, 'Color', linecolor(1,:));
% b=plot(rad2deg(F200_1(:,1)),F200_1(:,2),'LineWidth', 1, 'Color', linecolor(3,:));
% plot(rad2deg(F200_1(:,5)),F200_1(:,6),'LineWidth', 1, 'Color', linecolor(3,:));
% c=plot(rad2deg(F500_1(:,1)),F500_1(:,2),'LineWidth', 1, 'Color', linecolor(4,:));
% plot(rad2deg(F500_1(:,5)),F500_1(:,6),'LineWidth', 1, 'Color', linecolor(4,:));

a=plot(rad2deg(F100_10(:,1)),F100_10(:,2),'LineWidth', 1, 'Color', linecolor(2,:));
plot(rad2deg(F100_10(:,5)),F100_10(:,6),'LineWidth', 1, 'Color', linecolor(2,:));
b=plot(rad2deg(F200_10(:,1)),F200_10(:,2),'LineWidth', 1, 'Color', linecolor(5,:));
plot(rad2deg(F200_10(:,5)),F200_10(:,6),'LineWidth', 1, 'Color', linecolor(5,:));
c=plot(rad2deg(F500_10(:,1)),F500_10(:,2),'LineWidth', 1, 'Color', linecolor(6,:));
plot(rad2deg(F500_10(:,5)),F500_10(:,6),'LineWidth', 1, 'Color', linecolor(6,:));

hold off
pbaspect([2.5,1,1])
box on
% ylim([0,5000])
ylabel('Cutting force Ftc (N)')
xlabel('Gear rotation angle (\circ)')
legend([a,b,c],'Vc=100 r/min','Vc=200 r/min','Vc=500 r/min')
set(gca,'linewidth',1)

% force matrix under different cutting strategy, order of increased cutting
% speed

%%
Fstr = [ 4612, 3450, 1845;
        31800,17920,8003 ];

% Original grid
x = [1 2 3];     % columns
y = [1 2];       % rows
[X, Y] = meshgrid(x, y);

% New grid: interpolate to 3 rows and 5 columns
xq = linspace(1, 3, 5);   % 5 columns
yq = linspace(1, 2, 3);   % 3 rows
[Xq, Yq] = meshgrid(xq, yq);

% Interpolate
F_interp = interp2(X, Y, Fstr, Xq, Yq, 'linear');

% Display result
disp(F_interp);

figure
plot([100,200,300,400,500],F_interp(1,:),'mo-','LineWidth',1);
hold on
plot([100,200,300,400,500],F_interp(2,:),'bo-','LineWidth',1);
plot([100,200,300,400,500],F_interp(3,:),'ko-','LineWidth',1);
hold off
set(gca,'linewidth',1,'fontsize',16);
xlabel('Cutter rotation speed Vc(r/min)')
ylabel('Maximum cutting force (N)')
legend('Vg=1 r/min','Vg=5 r/min','Vg=10 r/min')