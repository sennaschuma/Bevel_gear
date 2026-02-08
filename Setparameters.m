clc;

% machine configuration.
% gear is on the C axis
% cutter is on the B axis
%% this file is to set the parameters of the machine tool and cutting parameters

%% set the cutter data
% readcutter_ori; % Read cutter from stl data p is cutter profile on XZ plane
readcutter; % Read cutter with double edge
close all
% addpath('./program240208/') % real cutter
% readcutter_real;
% cutter.profile=p; % Cutter profile ,the profile is on xz plane (y=0)
cutter.profilei=pin_act;
cutter.profileo=pout_act;

cutter.povit=[0 0 0]; % Position of cutter center
cutter.povitvector=[0 0 1]; % Axis of the tool
cutter.tipdia=100; % Diameter of Tool tip 

cutter.meshresotheta=deg2rad(0.2); % Resolution of theta
% cutter.meshresotheta=deg2rad(2); % Resolution of theta
cutter.Xo=[];cutter.Xi=[];
cutter.Yo=[];cutter.Yi=[];
cutter.Zo=[];cutter.Zi=[];

% cutter.simuangle=[0 2*pi]; % 描画する工具範囲(theta表記) 
cutter.simuangle=[-0.5*pi -0.1*pi]; % 描画する工具範囲(theta表記) 

%% simuangle内の工具の3次元点群を出力する
for i = cutter.simuangle(1):cutter.meshresotheta:cutter.simuangle(2)
    pin=rotz(rad2deg(i))*cutter.profilei';% 描画する軌跡

    cutter.Xi=[cutter.Xi;pin(1,:)];
    cutter.Yi=[cutter.Yi;pin(2,:)];
    cutter.Zi=[cutter.Zi;pin(3,:)];
end
for i = cutter.simuangle(1):cutter.meshresotheta:cutter.simuangle(2)
    pout=rotz(rad2deg(i))*cutter.profileo';

    cutter.Xo=[cutter.Xo;pout(1,:)];
    cutter.Yo=[cutter.Yo;pout(2,:)];
    cutter.Zo=[cutter.Zo;pout(3,:)];
end
% catenate
cutter.X=cat(2,cutter.Xi,cutter.Xo);
cutter.Y=cat(2,cutter.Yi,cutter.Yo);
cutter.Z=cat(2,cutter.Zi,cutter.Zo);


%% set cutter axis to the X axis (A axis)
[m,n]=size(cutter.X);
p=roty(90)*[reshape(cutter.X,1,[]);reshape(cutter.Y,1,[]);reshape(cutter.Z,1,[])];
% p=roty(180)*[reshape(cutter.X,1,[]);reshape(cutter.Y,1,[]);reshape(cutter.Z,1,[])];
cutter.X=reshape(p(1,:),m,n);
cutter.Y=reshape(p(2,:),m,n);
cutter.Z=reshape(p(3,:),m,n);
% cutterの中心点(Tipの中心点)を原点にする
cutter.X=cutter.X-min(min(cutter.X));
% close all
figure(1)
% surf(cutter.X,cutter.Y,cutter.Z,'facecolor','b','facealpha',0.2,'edgecolor','none')
hold on
% trajatory
surf(cutter.X(:,1:end/2),cutter.Y(:,1:end/2),cutter.Z(:,1:end/2),'facecolor','b','facealpha',0.1,'edgecolor','none')
surf(cutter.X(:,end/2+1:end),cutter.Y(:,end/2+1:end),cutter.Z(:,end/2+1:end),'facecolor','g','facealpha',0.1,'edgecolor','none')
% % fill 
% fill3(cutter.X(25,1:end/2),cutter.Y(25,1:end/2),cutter.Z(25,1:end/2),[0.8,0.8,0.8]);
% fill3(cutter.X(25+180,1:end/2),cutter.Y(25+180,1:end/2),cutter.Z(25+180,1:end/2),[0.8,0.8,0.8]);
% fill3(cutter.X(25+90,end/2+1:end),cutter.Y(25+90,end/2+1:end),cutter.Z(25+90,end/2+1:end),[0.8,0.8,0.8]);
% fill3(cutter.X(25+90+180,end/2+1:end),cutter.Y(25+90+180,end/2+1:end),cutter.Z(25+90+180,end/2+1:end),[0.8,0.8,0.8]);
% % edge
% plot3(cutter.X(25,1:end/2),cutter.Y(25,1:end/2),cutter.Z(25,1:end/2),'b--','LineWidth',1.5);
% plot3(cutter.X(25+180,1:end/2),cutter.Y(25+180,1:end/2),cutter.Z(25+180,1:end/2),'b-','LineWidth',1.5);
% plot3(cutter.X(25+90,end/2+1:end),cutter.Y(25+90,end/2+1:end),cutter.Z(25+90,end/2+1:end),'g--','LineWidth',1.5);
% plot3(cutter.X(25+90+180,end/2+1:end),cutter.Y(25+90+180,end/2+1:end),cutter.Z(25+90+180,end/2+1:end),'g-','LineWidth',1.5);
hold off
axis equal
% % shading interp
% figure
% plot3(cutter.X,cutter.Y,cutter.Z)
% xlabel('x');ylabel('y');zlabel('z');axis equal
% % save to transparented image
% set(gcf, 'color', 'none');    
% set(gca, 'color', 'none');
% exportgraphics(gcf,'transparent.emf',...   % since R2020a
%     'ContentType','vector',...
%     'BackgroundColor','none')

% stlwriter;

%% set the gear face parameter
gear.toothnumber=20;
gear.helixangle=35; %degree 
gear.faceangle=50.626;
gear.pitchangle=45;
gear.outerdia=74.53;
gear.pitchdia=70;
gear.innerdia=49.65;
gear.addendum=3.200;
gear.dedendum=3.839;
% gear.meanconedistance=29.34;
gear.facewidth=16;
gear.outconelength=gear.pitchdia/2/sin(deg2rad(gear.pitchangle));
gear.meanpitchdia=gear.pitchdia*(gear.outconelength-gear.facewidth/2)/gear.outconelength;
gear.meshresotheta=deg2rad(0.05); %resolution of work, theta axis 
% gear.meshresotheta=deg2rad(0.5);
% gear.meshresotheta=deg2rad(2);
gear.meshresorho=0.1; % resolution of work, r axis
% gear.meshresorho=0.4;
readgear; % Read work STL data
gear.X=X;
gear.Y=Y;
gear.Z=Z;

figure(2)
% contour3(gear.X,gear.Y,gear.Z)
surf(gear.X,gear.Y,gear.Z,'facecolor',[0.5,0.5,0.5],'edgecolor','none');
% shading interp;
view([90 45]);grid off
xlabel('x');ylabel('y');zlabel('z');axis equal
%% machine set parameters

% このあたりの出所や関係はgleason blank sheetから
machineset.pitchangle=-deg2rad(45);
machineset.tiltangle=deg2rad(4.94);
% machineset.tiltangle=deg2rad(2.94);
machineset.swivelangle=deg2rad(81.90);
% machineset.machinerootangle=-deg2rad(37.76);
machineset.machinerootangle=-deg2rad(34.76);
machineset.machinecentercrosspoint=-0.4108; %z
machineset.mountingdistance=37.7145;
machineset.slidingbase=-1.0996;
machineset.workoffset=-0.6087;
machineset.radialdistance=42.4496;
machineset.plunginginfeed=6.389;

% Vector from machine B_axis to Tool tip
machineset.BtoLevel=[-200 0 0];
machineset.Shank=[-140 0 0];
machineset.Tool=[-33 0 0];
machineset.BtoTool=machineset.BtoLevel+machineset.Shank+machineset.Tool;

% % Cradle's Rolling angle cofficients 
% % rolling parameters，先行研究に参照
% % c1>10c2
% % c1=0.690000;
% c1=0.6750000;
% c2=-0.005814;
% c3=0.000598;
% c4=-0.000997;
% c5=0.000023;
% c6=-0.000168;
% % c1=0.0239404;
% % c2=-0.0005814;
% % c3=0.000598;
% % c4=-0.000997;
% % c5=0.000023;
% % c6=-0.000168;
% 
% % c1=0.0639404;
% % c2=0.005814;
% % c3=0.000598;
% % c4=-0.000997;
% % c5=0.000023;
% % c6=-0.000168;
% 
% 
% 
% % considered only when it's rolling
% 
% cradle.C=[c1 c2 c3 c4 c5 c6];
% cradle.sixcof=factorial([1 2 3 4 5 6]);

% Machine Operation Log
MachineLog={[0 0 0],0,0,"Initial Log"};






