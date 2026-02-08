% compare the hardness variance of LPBF gear
clc
clear
close all

hvv=[300,200,50];
% % bar plot
% X = categorical({'Small','Medium','Large','Extra Large'});
% X = reordercats(X,{'Small','Medium','Large','Extra Large'});
% Y = [10 21 33 52];
% bar(X,Y)

% compare surface roughness plot

ratio=categorical ({'10','20','50','100','200','500'});
ratio=reordercats (ratio,{'10','20','50','100','200','500'});
Sa= [20.9,9.9,3.8,1.8,0.8,0.2];
Sq= [31.2,15.1,5.8,2.8,1.2,0.3];
bar(ratio(end-1:end),[Sa(1,end-1:end)',Sq(1,end-1:end)']);
% bar(ratio,[Sa',Sq'])
ylabel('Surface roughness (µm)');
xlabel('The ratio of Vc/Vg');
% legend('Sa','Sq')
ylim([0,1.5])
% ylim([0,35])

set(gca,'fontsize',16,'linewidth',1)

% % compare surface hardness plot
% 
% ratio=categorical ({'100','200','500'});
% ratio=reordercats (ratio,{'100','200','500'});
% S1= [648,648,3.8];
% S2= [20.9,9.9,3.8];
% S3= [20.9,9.9,3.8];
% % bar(ratio(end-1:end),[Sa(1,end-1:end)',Sq(1,end-1:end)']);
% bar(ratio,[S1',S2',S3'])
% ylabel('Vickers hardness at surface (HV)');
% xlabel('Cutter rotation speed (r/min)');
% % legend('Sa','Sq')
% % ylim([0,1.5])
% ylim([0,35])
% set(gca,'fontsize',16,'linewidth',1)