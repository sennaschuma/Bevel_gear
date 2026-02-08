%% para cutting model
tool.rakeangle=deg2rad(12);
% tool.rakeangle=deg2rad(-12):deg2rad(1):deg2rad(12);
tool.flankangle=deg2rad(12);
tool.inclineangle=deg2rad(20);
% tool.inclineangle=-deg2rad(20):deg2rad(1):deg2rad(20);
cut.shearangle=deg2rad(24);
cut.frictioncoefficient=0.2;
cut.frictionangle=atan(cut.frictioncoefficient);%rad
cut.distributionexponent=3;
cut.chipflowangle=tool.inclineangle;
cut.efficientrakeangle=sin(cut.chipflowangle).*sin(tool.inclineangle)+...
    cos(cut.chipflowangle).*cos(tool.inclineangle)*sin(tool.rakeangle);
% ucg thickness affect chip ratio
% cut.ucgthickness=[5,8,10,11.5,13;13,28,35,42,50;25,50,60,68,75]*10^(-3);% 5x3
% very important, decide the variance at strain and temperature
% input ucg thickness tu
cut.ucgthickness=tu;% mm
% cut.chipratio=cut.ucgthickness./(3.8*(cut.ucgthickness).^1.15);
cut.chipratio=(2*sin(cut.shearangle)*cos(cut.frictionangle))/...
    ((cut.distributionexponent+2)*sin(cut.shearangle+cut.frictionangle-cut.efficientrakeangle));
cut.shearanglead=cut.chipratio*cos(tool.rakeangle)./(1-cut.chipratio*sin(tool.rakeangle));
% rad2deg(cut.shearanglead)
cut.deltax=5e-6; % unit,m
% cut.velocity=repmat([100,200,500],3,1)*0.10472*0.05;% m/s, 3x3 matrix
% cut.velocity=repmat([100,200,300,400,500],3,1)*0.10472*0.05;% m/s, 5x3 matrix
cut.velocity=200*0.10472*0.05;

cut.shearyieldstress=676;
cut.temperatureambient=20;

cut.distributionexponent=3;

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
% cut=johnsoncook(cut,tool);
% cut.shearyieldstressad

%% cutting coefficient
% cutting force coefficient, N/mm2
Ktc=(cut.shearyieldstress./sin(cut.shearangle)).*(cos(cut.frictionangle-tool.rakeangle)+(tan(tool.inclineangle)).^2*sin(cut.frictionangle))...
    ./sqrt((cos(cut.shearangle+cut.frictionangle-tool.rakeangle)).^2+(tan(tool.inclineangle)).^2*(sin(cut.frictionangle))^2);
% normal force(normal to machined surface)
Kfc=(cut.shearyieldstress./sin(cut.shearangle)).*(cos(cut.frictionangle-tool.rakeangle)*tan(tool.inclineangle)-tan(tool.inclineangle)*sin(cut.frictionangle))...
    ./sqrt((cos(cut.shearangle+cut.frictionangle-tool.rakeangle)).^2+(tan(tool.inclineangle)).^2*(sin(cut.frictionangle))^2);
% tangent force
Krc=(cut.shearyieldstress./(sin(cut.shearangle)*cos(tool.inclineangle))).*(sin(cut.frictionangle-tool.rakeangle)...
    ./sqrt((cos(cut.shearangle+cut.frictionangle-tool.rakeangle)).^2+tan(tool.inclineangle).^2*(sin(tool.rakeangle)).^2));

% Resultant cutting force
Kr=sqrt(Ktc.^2+Kfc.^2+Krc.^2);

size(Kr)

% strain energy
% Ut=0.002*Kr*10^6;
Ut=0.003*Kr*10^6;
% M_avg=2.6;
% input M
[rho,Hv]=GND_section(M,Ut);