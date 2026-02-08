%% para cutting model
tool.rakeangle=deg2rad(12);
% tool.rakeangle=deg2rad(-12):deg2rad(1):deg2rad(12);
tool.flankangle=deg2rad(12);
tool.inclineangle=deg2rad(20);
% tool.inclineangle=-deg2rad(20):deg2rad(1):deg2rad(20);
cut.shearangle=deg2rad(24);
% ucg thickness affect chip ratio
% cut.ucgthickness=[5,8,13;13,28,50;25,50,75]*10^(-3);% mm, [1,1,1;5,5,5;10,10,10]
% cut.ucgthickness=[5,8,10,11.5,13;13,28,35,42,50;25,50,60,68,75]*10^(-3);% 5x3
cut.ucgthickness=[13,11.5,10,8,5;50,42,35,28,13;75,68,60,50,25]*10^(-3);% 5x3
cut.edgelength=[];
% very important, decide the variance at strain and temperature
cut.chipratio=cut.ucgthickness./(3.4*(cut.ucgthickness).^1.05);
cut.shearanglead=cut.chipratio*cos(tool.rakeangle)./(1-cut.chipratio*sin(tool.rakeangle));
rad2deg(cut.shearanglead)
cut.deltax=5e-6; % unit,m
cut.frictioncoefficient=0.2;
cut.frictionangle=atan(cut.frictioncoefficient);%rad
cut.velocity=repmat([100,200,500],3,1)*0.10472*0.05;% m/s, 3x3 matrix
cut.velocity=repmat([100,200,300,400,500],3,1)*0.10472*0.05;% m/s, 5x3 matrix

cut.shearyieldstress=676;
cut.temperatureambient=20;

cut.distributionexponent=3;
cut.chipflowangle=tool.inclineangle;
cut.efficientrakeangle=sin(cut.chipflowangle).*sin(tool.inclineangle)+...
    cos(cut.chipflowangle).*cos(tool.inclineangle)*sin(tool.rakeangle);
% cut.chipratio=(2*sin(cut.shearangle)*cos(cut.frictionangle))/...
%     ((cut.distributionexponent+2)*sin(cut.shearangle+cut.frictionangle-cut.efficientrakeangle));
cut.sheardeformation=tan(cut.shearangle-cut.efficientrakeangle)+1/tan(cut.shearangle);

cut.shearstressexit=cut.shearyieldstress;
cut.normalstresstip=cut.shearstressexit*cut.chipratio*((cut.distributionexponent+1)/sin(cut.shearangle))*...
    cos(cut.shearangle+cut.frictionangle-cut.efficientrakeangle);
% thermal property
cut.thermaldiff=4.7;% mm2/s
cut.thermalcond=16e-3;% W/(mm*K)
cut.heatfracf=0.8;
cut.heatfracr=0.2;
cut.density=7.8;%g/cm3
cut.specificheat=0.460;% j/g*c
cut.heatflux=cut.shearstressexit*cut.velocity*10^6;
cut.temproom=20;
%rough temperature
% cut.temp=cut.temproom+cut.heatflux.*sqrt(pi*cut.ucgthickness/2)./(2*cut.thermalcond*sqrt(cut.density*cut.specificheat*cut.velocity));

% cut.shearyieldstress=676;%MPa=1N/mm2, johnson-Cook?
cut=johnsoncook(cut,tool);
cut.shearyieldstressad

%% cutting coefficient
% % cutting force
% Ktc=(cut.shearyieldstress/sin(cut.shearangle))*(cos(cut.frictionangle-tool.rakeangle)+(tan(tool.inclineangle))^2*sin(cut.frictionangle))...
%     /sqrt((cos(cut.shearangle+cut.frictionangle-tool.rakeangle))^2+(tan(tool.inclineangle))^2*(sin(cut.frictionangle))^2);
% % normal force(normal to machined surface)
% Kfc=(cut.shearyieldstress/sin(cut.shearangle))*(cos(cut.frictionangle-tool.rakeangle)*tan(tool.inclineangle)-tan(tool.inclineangle)*sin(cut.frictionangle))...
%     /sqrt((cos(cut.shearangle+cut.frictionangle-tool.rakeangle))^2+(tan(tool.inclineangle))^2*(sin(cut.frictionangle))^2);
% % tangent force
% Krc=(cut.shearyieldstress/(sin(cut.shearangle)*cos(tool.inclineangle)))*(sin(cut.frictionangle-tool.rakeangle)...
%     /sqrt((cos(cut.shearangle+cut.frictionangle-tool.rakeangle))^2+tan(tool.inclineangle)^2*(sin(tool.rakeangle))^2));
% cutting force coefficient, N/mm2
Ktc=(cut.shearyieldstressad./sin(cut.shearangle)).*(cos(cut.frictionangle-tool.rakeangle)+(tan(tool.inclineangle)).^2*sin(cut.frictionangle))...
    ./sqrt((cos(cut.shearangle+cut.frictionangle-tool.rakeangle)).^2+(tan(tool.inclineangle)).^2*(sin(cut.frictionangle))^2);
% normal force(normal to machined surface)
Kfc=(cut.shearyieldstressad./sin(cut.shearangle)).*(cos(cut.frictionangle-tool.rakeangle)*tan(tool.inclineangle)-tan(tool.inclineangle)*sin(cut.frictionangle))...
    ./sqrt((cos(cut.shearangle+cut.frictionangle-tool.rakeangle)).^2+(tan(tool.inclineangle)).^2*(sin(cut.frictionangle))^2);
% tangent force
Krc=(cut.shearyieldstressad./(sin(cut.shearangle)*cos(tool.inclineangle))).*(sin(cut.frictionangle-tool.rakeangle)...
    ./sqrt((cos(cut.shearangle+cut.frictionangle-tool.rakeangle)).^2+tan(tool.inclineangle).^2*(sin(tool.rakeangle)).^2));

% Resultant cutting force coefficient
Kr=sqrt(Ktc.^2+Kfc.^2+Krc.^2);

% cutting force
F=Kr.*cut.ucgthickness.^1.5;

% strain energy
Ut=0.002*Kr*10^6;
M_avg=2.6;
[rho,Hv]=GND_section(M_avg,Ut);

%% plot
close all
figure
plot([100,200,300,400,500],cut.chipratio(1,:),'mo-','linewidth',1);
hold on
plot([100,200,300,400,500],cut.chipratio(2,:),'bo-','linewidth',1);
plot([100,200,300,400,500],cut.chipratio(3,:),'ko-','linewidth',1);
hold off
set(gca,'linewidth',1);
xlabel('Cutter rotation speed Vc(r/min)')
ylabel('Chip thickness ratio')
legend('Vg=1 r/min','Vg=5 r/min','Vg=10 r/min','Location','northwest')
% % figure
% % plot([100,200,300,400,500],cut.shearyieldstressad(1,:),'mo-','linewidth',1);
% % hold on
% % plot([100,200,300,400,500],cut.shearyieldstressad(2,:),'bo-','linewidth',1);
% % plot([100,200,300,400,500],cut.shearyieldstressad(3,:),'ko-','linewidth',1);
% % hold off
% % set(gca,'linewidth',1);
% % xlabel('Cutter rotation speed Vc(r/min)')
% % ylabel('Shear strength (MPa)')
% % legend('Vg=1 r/min','Vg=5 r/min','Vg=10 r/min')
% % ylim([900,940])
% 
% figure
% plot([100,200,300,400,500],cut.shearstrain(1,:),'mo-','linewidth',1);
% hold on
% plot([100,200,300,400,500],cut.shearstrain(2,:),'bo-','linewidth',1);
% plot([100,200,300,400,500],cut.shearstrain(3,:),'ko-','linewidth',1);
% hold off
% set(gca,'linewidth',1);
% xlabel('Cutter rotation speed Vc(r/min)')
% ylabel('Shear strain ε')
% % legend('Vg=1 r/min','Vg=5 r/min','Vg=10 r/min')
% % ylim([900,940])
% 
% figure
% plot([100,200,300,400,500],cut.shearstrainrate(1,:),'mo-','linewidth',1);
% hold on
% plot([100,200,300,400,500],cut.shearstrainrate(2,:),'bo-','linewidth',1);
% plot([100,200,300,400,500],cut.shearstrainrate(3,:),'ko-','linewidth',1);
% hold off
% set(gca,'linewidth',1);
% xlabel('Cutter rotation speed Vc(r/min)')
% ylabel('Shear strain rate ε-')
% % legend('Vg=1 r/min','Vg=5 r/min','Vg=10 r/min')
% % ylim([900,940])
% 
figure
plot([100,200,300,400,500],cut.temp(1,:),'mo-','linewidth',1);
hold on
plot([100,200,300,400,500],cut.temp(2,:),'bo-','linewidth',1);
plot([100,200,300,400,500],cut.temp(3,:),'ko-','linewidth',1);
hold off
set(gca,'linewidth',1);
xlabel('Cutter rotation speed Vc(r/min)')
ylabel('Average temp of the shear band (℃)')
% close all
% figure
% yyaxis left
% plot([100,200,300,400,500],Kr(1,:)/10^3,'mo-','linewidth',1);
% hold on
% plot([100,200,300,400,500],Kr(2,:)/10^3,'bo-','linewidth',1);
% plot([100,200,300,400,500],Kr(3,:)/10^3,'ko-','linewidth',1);
% hold off
% ylabel('Specific cutting energy (J/mm3)')
% ax = gca;  % Get current axes
% ax.YAxis(1).Color = 'k';  % Left y-axis color (blue)
% yyaxis right
% % yticks([])
% % yticklabels({'880' '896' '912' '928' '944' '960'})
% yticklabels({'740' '768' '796' '824' '852' '880'})
% ax = gca;  % Get current axes
% ax.YAxis(2).Color = 'k';  % Left y-axis color (blue)
% ylabel('Shear strength (MPa)')
% set(gca,'linewidth',1);
% xlabel('Cutter rotation speed Vc(r/min)')
% 
% % close all
% figure
% plot([100,200,300,400,500],Hv(1,:)/10^6,'mo-','LineWidth',1);
% hold on
% plot([100,200,300,400,500],Hv(2,:)/10^6,'bo-','LineWidth',1);
% plot([100,200,300,400,500],Hv(3,:)/10^6,'ko-','LineWidth',1);
% hold off
% set(gca,'linewidth',1,'fontsize',16);
% xlabel('Cutter rotation speed Vc(r/min)')
% ylabel('Vickers hardness (HV)')
% legend('Vg=1 r/min','Vg=5 r/min','Vg=10 r/min')
% 
% 
% figure
% plot([100,200,300,400,500],F(1,:),'mo-','LineWidth',1);
% hold on
% plot([100,200,300,400,500],F(2,:),'bo-','LineWidth',1);
% plot([100,200,300,400,500],F(3,:),'ko-','LineWidth',1);
% hold off
% set(gca,'linewidth',1,'fontsize',16);
% xlabel('Cutter rotation speed Vc(r/min)')
% ylabel('Cutting force (N)')
% legend('Vg=1 r/min','Vg=5 r/min','Vg=10 r/min')