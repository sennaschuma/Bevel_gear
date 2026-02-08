% clc
% clear
% close all
%% ucg calculation
% define work/cradle rotation angle per blade per cutter rotation (1 pass)
%% cutting parameter setting
cutterq.num = 10;
cutterq.rotatespeed = 150*0.10472;% suggested by the KHK gear,rad/s, 100,200,500

% work rotate speed ?->cradle rotate speed, 10 or 1
work.rotatespeed = feed*0.10472; % rad/s

% resolution of time, period per cutter rot
simu.timeres=2*pi/cutterq.rotatespeed;%s

tic
% cutting simu
% plunge_cut;
load 05000-05002-plunge-double-edge-fine-0414-right-rake.mat;

% % time period edge rotate one mesh
simu.timecuttermesh=cutter.meshresotheta/cutterq.rotatespeed;
simu.timeout2in=simu.timeres/cutterq.num/2;
simu.timemeshnum=simu.timeout2in/simu.timecuttermesh;

% force matrix
% 单数是in blade，双数out blade
% simu.timeforce=simu.timecuttermesh:simu.timecuttermesh:simu.timeres;
simu.timeforceone=(simu.timecuttermesh:simu.timecuttermesh:simu.timemeshnum*simu.timecuttermesh)';

generate_convex;

% generate_concave;

% save surf-150-1-36deg-theta04.mat gear

toc


% atan(cross(meshain.FaceNormals(1,:),edge.normal(1,1,:))/dot(meshain.FaceNormals(1,:),edge.normal(1,1,:)))

% tu_in_compare=[];tu_out_compare=[];edge.cum_distancet=[];turning_points=[];
% tu_in_compare=[tu_in_compare;tu_in_new];tu_out_compare=[tu_out_compare;tu_out_new];
% edge.cum_distancet=[edge.cum_distancet,edge.cum_distance];
% turning_points=[turning_points;[closestidx1,closestidx2,closestidx3,closestidx4]];

% close all
%     Fig=figure;
%     hold on
%     % plot(edge.cum_distancet(turning_points(1,2)-1:turning_points(1,1),1),tu_in_compare(1,:)','b-');
%     % plot(edge.cum_distancet(turning_points(1,4):turning_points(1,3),1),tu_out_compare(1,:)','r-');
%     % plot(edge.cum_distancet(turning_points(2,2)-1:turning_points(2,1),1),tu_in_compare(2,:)','b-');
%     % plot(edge.cum_distancet(turning_points(2,4):turning_points(2,3),1),tu_out_compare(2,:)','r-');
%     % plot(edge.cum_distancet(turning_points(3,2)-1:turning_points(3,1),1),tu_in_compare(3,:)','b-');
%     % plot(edge.cum_distancet(turning_points(3,4):turning_points(3,3),1),tu_out_compare(3,:)','r-');
% % work speed 20
%     % plot(edge.cum_distance(closestidx2-2:closestidx1+1),[0;tu_in_new';0],'r-');
%     % plot(edge.cum_distance(closestidx4-1:closestidx3+1),[0;tu_out_new';0],'r-');
%     % work speed 10
%     % plot(edge.cum_distance(closestidx2:closestidx1+1),[0;tu_in_new';0],'b-');
%     % plot(edge.cum_distance(closestidx4+4:closestidx3+1),[0;tu_out_new';0],'b-');
%     % work speed 1
%     % plot(edge.cum_distance(closestidx2:closestidx1+1),[0;tu_in_new';0],'color',[0.6350 0.0780 0.1840]);
%     % plot(edge.cum_distance(closestidx4:closestidx3+1),[0;tu_out_new';0],'color',[0.6350 0.0780 0.1840]);
% % cutting speed 500
%     % plot(edge.cum_distance(closestidx2:closestidx1),[0;tu_in_new';0],'r-');
%     % plot(edge.cum_distance(closestidx4:closestidx3+4),[0;tu_out_new';0],'r-');
%     % cutting speed 230
%     % plot(edge.cum_distance(closestidx2:closestidx1+1),[0;tu_in_new';0],'b-');
%     % plot(edge.cum_distance(closestidx4+4:closestidx3+1),[0;tu_out_new';0],'b-');
%     % cutting speed 100
%     plot(edge.cum_distance(closestidx2-1:closestidx1+1),[0;tu_in_new';0],'color',[0.6350 0.0780 0.1840]);
%     plot(edge.cum_distance(closestidx4-1:closestidx3+1),[0;tu_out_new';0],'color',[0.6350 0.0780 0.1840]);
% 
% 
%     % legend('inner blade','outer blade');
%     legend off
%     pbaspect([1,0.6,1])
%     xlabel('Cumulative distance along edge (mm)')
%     ylabel('UCG thickness (mm)')
%     set(gca,'fontsize',14);
%     % xlim([0 edge.cum_distance(end)])
%     xlim([0 12])
%     xticks([0,2,4,6,8,10,12])
%     set(gca,'LineWidth',1.5)
%     % size(edge.cum_distancet(turning_points(1,2)-1:turning_points(1,1),1))
%     % size(tu_in_compare(1,:)')
%     savefig('ucgthickness-cutspeed.fig')









