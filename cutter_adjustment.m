clc
clear
close all

%% import sparse points array
pointsc=[0 41.53817 49.11141 49.5579 49.86141 50.35406 55 55 0; 15.3 15.3 0.27495 0 0 0.5 18.0491 33 33]';

% pointsr=[0 44.76 48.8977 49.35 49.6477 50.4021 55 55 0; 8.55 8.55 0.2733 0 0 0.5 16.83 33 33]';
pointsr=[0 41.53817 49.11141 49.5579 49.86141 50.55406 55 55 0; 15.3 15.3 0.27495 0 0 0.5 17.1993 33 33]';

pointsm=[0 41.33817 48.91141 49.3579 49.66141 50.35406 55 55 0; 15.3 15.3 0.27495 0 0 0.5 18.0491 33 33]';

%% interplate the points array
lrc=pointsc;
lrr=pointsr;
lrm=pointsm;
% lr_new=sortrows(lr_new);
xc=lrc(:,1);zc=lrc(:,2);
pc=interparc(1000,xc,zc,'linear'); %線形補完する
xr=lrr(:,1);zr=lrr(:,2);
pr=interparc(1000,xr,zr,'linear');
xm=lrm(:,1);zm=lrm(:,2);
pm=interparc(1000,xm,zm,'linear');

figure
% plot(xc,zc,'ro');hold on;
% plot(xr,zr,'bo');
% plot(xm,zm,'ko');
hold on
plot(pc(:,1),pc(:,2),'.r'); 
plot(pr(:,1),pr(:,2),'sb'); 
plot(pm(:,1),pm(:,2),'*k'); 
hold off
legend('current cutter','cutter1','cutter2')
xlim([0 55]);axis equal;
%% 最終的にpが使用するxz平面上のcutter profileとなる。

axis equal;