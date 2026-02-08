%% para cutting model
tool.rakeangle=deg2rad(6);
% tool.rakeangle=deg2rad(-12):deg2rad(1):deg2rad(12);
tool.flankangle=deg2rad(12);
tool.inclineangle=deg2rad(20);
% tool.inclineangle=-deg2rad(20):deg2rad(1):deg2rad(20);
cut.shearangle=deg2rad(24);
cut.frictioncoefficient=0.2;
cut.frictionangle=atan(cut.frictioncoefficient);%rad
cut.shearyieldstress=676; % MPa=1N/mm2, johnson-Cook?
cut.distributionexponent=3;
cut.chipflowangle=tool.inclineangle;
cut.efficientrakeangle=sin(cut.chipflowangle).*sin(tool.inclineangle)+...
    cos(cut.chipflowangle).*cos(tool.inclineangle)*sin(tool.rakeangle);
cut.chipratio=(2*sin(cut.shearangle)*cos(cut.frictionangle))/...
    ((cut.distributionexponent+2)*sin(cut.shearangle+cut.frictionangle-cut.efficientrakeangle));
cut.sheardeformation=tan(cut.shearangle-cut.efficientrakeangle)+1/tan(cut.shearangle);
cut.shearstressexit=cut.shearyieldstress;
cut.normalstresstip=cut.shearstressexit*cut.chipratio*((cut.distributionexponent+1)/sin(cut.shearangle))*...
    cos(cut.shearangle+cut.frictionangle-cut.efficientrakeangle);
% thermal property
cut.thermaldiff=4.7;% mm2/s
cut.thermalcond=16e-3;% W/(mm*K)
cut.heatfracf=0.8;
cut.heatfracr=0.2;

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
Ktc=(cut.shearyieldstress/sin(cut.shearangle)).*(cos(cut.frictionangle-tool.rakeangle)+(tan(tool.inclineangle)).^2*sin(cut.frictionangle))...
    ./sqrt((cos(cut.shearangle+cut.frictionangle-tool.rakeangle)).^2+(tan(tool.inclineangle)).^2*(sin(cut.frictionangle))^2);
% normal force(normal to machined surface)
Kfc=(cut.shearyieldstress/sin(cut.shearangle)).*(cos(cut.frictionangle-tool.rakeangle)*tan(tool.inclineangle)-tan(tool.inclineangle)*sin(cut.frictionangle))...
    ./sqrt((cos(cut.shearangle+cut.frictionangle-tool.rakeangle)).^2+(tan(tool.inclineangle)).^2*(sin(cut.frictionangle))^2);
% tangent force
Krc=(cut.shearyieldstress./(sin(cut.shearangle)*cos(tool.inclineangle))).*(sin(cut.frictionangle-tool.rakeangle)...
    ./sqrt((cos(cut.shearangle+cut.frictionangle-tool.rakeangle)).^2+tan(tool.inclineangle).^2*(sin(tool.rakeangle)).^2));

% Resultant cutting force
Kr=sqrt(Ktc.^2+Kfc.^2+Krc.^2);
