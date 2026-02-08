%% generate convex ucg

% import rolling condition, roll direction from heel to toe
cradle.rotation=[0 deg2rad(36)];

% total time per teeth
simu.time = (cradle.rotation(2)-cradle.rotation(1))/(-work.rotatespeed);% s

% resolution of roll, period of a blade in one rotation
work.degconvex=work.rotatespeed*simu.timeres/10;% one move within 0.1s

% cradle.C=[c1 c2 c3 c4 c5 c6];
cradle.C=[0.6453388, -0.0556658, -1.519e-04, -0.0021085, 9.76e-05, 6.945e-04];
cradle.sixcof=factorial([1 2 3 4 5 6]);

cradle.gearangle=0;
cradle.gearcutterrela=[];%rad
cradle.cutterangleix=0;
chip_x=[];

for angi=cradle.rotation(1):work.degconvex:cradle.rotation(2)% vectors increasing by 0.01 deg
    gearanglei=cradle.gearangle+angi;
    cradle.cutteranglei=cradle.cutterangleix+cradle.C./cradle.sixcof*[gearanglei gearanglei^2 gearanglei^3 gearanglei^4 gearanglei^5 gearanglei^6]';
    cradle.gearcutterrela=[cradle.gearcutterrela;gearanglei,cradle.cutteranglei];
end


% parameters out of generating loop
% initial force
F.tcinall=[];F.tcoutall=[];F.fcoutall=[];F.rcoutall=[];
F.fcinall=[];
F.rcinall=[];
% initial ucg
% initial contact area
dA.intotal=[];
dA.outtotal=[];

% plot
n = length(cradle.gearcutterrela); % 6 个点
hue_values = linspace(0, 1, n); % 绿色 (1/3) -> 紫色 (5/6) 在 HSV 颜色空间
colors = hsv2rgb([hue_values(:), ones(n,1), ones(n,1)]); % 转换到 RGB


%% begain to rolling
theta0=0;
% for iroll=2:length(cradle.gearcutterrela)
iroll=2
    % rolling
    [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,rad2deg(cradle.gearcutterrela(iroll,1)));
    % edge at (i-1)th position
    [n,m]=size(cutter.X);
    % eccentric error
    thetaduringpass=cutterq.rotatespeed*simu.timeres/10*1+theta0;
    e0=5e-3;
    rt=[e0*cos(thetaduringpass);e0*sin(thetaduringpass);0;1];

    % cutter plane to cartesian
    Tc = [rotatePlane(cradle.vector,[0,0,1]),   zeros(3,1);
      zeros(1,3),      1      ];
    rt=Tc*rt;
    Tec=[1,0,0,rt(1);0,1,0,rt(2);0,0,1,0;0,0,0,1];
    cutterXYZ=[reshape(cutter.X,[],1),reshape(cutter.Y,[],1),reshape(cutter.Z,[],1),ones(n*m,1)]';
    cutterXYZ=Tec*cutterXYZ;
    cutter.X=reshape(cutterXYZ(1,:),n,m);
    cutter.Y=reshape(cutterXYZ(2,:),n,m);
    cutter.Z=reshape(cutterXYZ(3,:),n,m);
    % edge size n*3m;
    edge_ori=[reshape(cutter.X,[],1),reshape(cutter.Y,[],1),reshape(cutter.Z,[],1)];
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint,rad2deg(cradle.gearcutterrela(iroll,2)), ...
                                            cradle.vector);


    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
            rad2deg(cradle.gearcutterrela(iroll,2)),cradle.vector);     

    % interect process, in or out
    % revser for check
    [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,-1*rad2deg(machineset.machinerootangle));
    [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,-1*rad2deg(machineset.machinerootangle));
    
    % check from the x axis, smaller x replaced
    Xiin=griddata(reshape(cutter.Y(:,1:end/2),[],1),reshape(cutter.Z(:,1:end/2),[],1),reshape(cutter.X(:,1:end/2),[],1),...
                gear.Y,gear.Z);
    % Xiout=griddata(reshape(cutter.Y(:,end/2+1:end),[],1),reshape(cutter.Z(:,end/2+1:end),[],1),reshape(cutter.X(:,end/2+1:end),[],1),...
    %         gear.Y,gear.Z);
    Xi=griddata(reshape(cutter.Y,[],1),reshape(cutter.Z,[],1),reshape(cutter.X,[],1),...
        gear.Y,gear.Z);

    index=find(gear.X>Xi);
    indexin=find(gear.X>Xiin); 
    indexout=setdiff(index,indexin);% the left part in index except indexin

    gear.NewX=gear.X;
    gear.NewX(index)=Xi(index);

    %% Draw chip 
    XW_bef=gear.X;XW_aft=gear.NewX;
    % XW_aftin=gear.NewXin;XW_aftout=gear.NewXout;
    nochip_index.x=find(abs(XW_bef-XW_aft)<5*10^(-4)); %% non UCG area
    XW_aft(nochip_index.x) = nan;
    XW_bef(nochip_index.x) = nan; 
    
    DX=abs(XW_bef-XW_aft);% the difference between ith roll and (i-1)th roll


    gear.X=gear.NewX;
    gear.aY=gear.Y;gear.bY=gear.Y;gear.cY=gear.Y;
    gear.aZ=gear.Z;gear.bZ=gear.Z;gear.cZ=gear.Z;

    % revser back
    [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.machinerootangle));
    [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,rad2deg(machineset.machinerootangle));
    [XW_aft,gear.aY,gear.aZ]=mroty(XW_aft,gear.aY,gear.aZ,rad2deg(machineset.machinerootangle));
    [XW_bef,gear.cY,gear.cZ]=mroty(XW_bef,gear.cY,gear.cZ,rad2deg(machineset.machinerootangle));
    % [DX,gear.bY,gear.bZ]=mroty(DX,gear.bY,gear.bZ,rad2deg(machineset.machinerootangle));
    gear.Z(gear.Z<gearzmin)=NaN;
    
%%  draw fix the cut position 
     % reverse gear back  
     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     % [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [cutter.X,cutter.Y,cutter.Z]=mrotz(cutter.X,cutter.Y,cutter.Z,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotz(cutter_center(1),...
         cutter_center(2),cutter_center(3),-rad2deg(cradle.gearcutterrela(iroll,1)));  

     % edge at ith position
    edge_move=[reshape(cutter.X,[],1),reshape(cutter.Y,[],1),reshape(cutter.Z,[],1)];
     %% cutting direction, try to calculate the instaneous rake
     % roll direction
     roll.displacement=edge_move-edge_ori;
     roll.dir=normr(roll.displacement);
     % roll speed
     roll.velocity=roll.displacement/0.1;% mm/s
     % function to define tangent vector to cutter periphery, edge.diameter
     [edge.inivelocitydir,edge.diameter]=tangent_periphery(edge_move,cutter_center,cutter_axis_vector);% pointsnum*3
     edge.realvelocitydir=normr(edge.inivelocitydir*cutterq.rotatespeed+roll.dir.*roll.velocity);
     % cutting direction(vector) in global coordinate
     edge.realvelocitydirg=reshape(edge.realvelocitydir,n,m,3);
     % cutting edge, ~(u,v), v is the edge
     edge.move3=reshape(edge_move,n,m,3);
     % normal vector of the edge, ~(u,v)
     edge.normal=zeros(n,m,3);    
     for ix=1:n
         % inner blade
         vin1=squeeze(edge.move3(ix,round(m/2),:)-edge.move3(ix,1,:));
         vin2=squeeze(edge.move3(ix,round(m/4),:)-edge.move3(ix,1,:));
         edgeinn=normr(cross(vin1/norm(vin1),vin2/norm(vin2))')';
         edge.normal(ix,1:m/2,:)=repmat(reshape(edgeinn,[1,1,3]),[1,m/2,1]);
         % out blade
         vout1=squeeze(edge.move3(ix,end,:)-edge.move3(ix,round(m/2),:));
         vout2=squeeze(edge.move3(ix,round(3*m/4),:)-edge.move3(ix,round(m/2),:));
         edgeoutn=normr(cross(vout1/norm(vout1),vout2/norm(vout2))')';
         edge.normal(ix,m/2+1:end,:)=repmat(reshape(edgeoutn,[1,1,3]),[1,m/2,1]);
     end
      % tangent vector
     edge.tangent=zeros(size(edge.move3));
     edge_diff=edge.move3(:,2:end,:)-edge.move3(:,1:end-1,:);
     edge.tangent(:,1:end-1,:)=edge_diff;


%      %% force , ucg and M in one rot
    [F,s,dA,edge]=cal_chip_profile_incline_seperate_edge_iso(XW_aft,XW_bef,indexin,indexout,gear,cutter,edge,machineset,simu,F,dA);
    % fill the no cut period
    nocutin=nan(0.2*pi/cutter.meshresotheta-length(F.tcin),1);% 0.2*pi是两个内/外刀之间的相位差，./cutter的res得到的是edge数量
    nocutout=nan(0.2*pi/cutter.meshresotheta-length(F.tcout),1);
    % cat in all matrix, consider in time series
    F.tcinall=cat(1,F.tcinall,[F.tcin;nocutin]);
    F.fcinall=cat(1,F.fcinall,[F.fcin;nocutin]);
    F.rcinall=cat(1,F.rcinall,[F.rcin;nocutin]);
    F.tcoutall=cat(1,F.tcoutall,[F.tcout;nocutout]);
    F.fcoutall=cat(1,F.fcoutall,[F.fcout;nocutout]);
    F.rcoutall=cat(1,F.rcoutall,[F.rcout;nocutout]);
    % cat contact area
    dA.intotal=cat(1,dA.intotal,[dA.int;nocutin]);
    dA.outtotal=cat(1,dA.outtotal,[dA.outt;nocutout]);


     % return to gear cut position  
     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,rad2deg(cradle.gearcutterrela(iroll,1)));
     [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,rad2deg(cradle.gearcutterrela(iroll,1)));
     [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,rad2deg(cradle.gearcutterrela(iroll,1)));
     [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,rad2deg(cradle.gearcutterrela(iroll,1)));
     [cutter.X,cutter.Y,cutter.Z]=mrotz(cutter.X,cutter.Y,cutter.Z,rad2deg(cradle.gearcutterrela(iroll,1)));
     [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotz(cutter_center(1),...
         cutter_center(2),cutter_center(3),rad2deg(cradle.gearcutterrela(iroll,1)));  


     % reverse cutter back (disable to see finished position)     
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint, ...
                                            -1*rad2deg(cradle.gearcutterrela(iroll,2)), ...
                                            cradle.vector);

    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
        -rad2deg(cradle.gearcutterrela(iroll,2)),cradle.vector);

     % reverse gear back  (disable to see finished position)
     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,-rad2deg(cradle.gearcutterrela(iroll,1))); 

% end

% total time
simu.timeforcetotalinp=linspace(0,simu.timeres*iroll/cutterq.num,size(F.tcinall,1))';
simu.timeforcetotaloutp=linspace(simu.timeout2in,simu.timeres*iroll/cutterq.num+simu.timeout2in,size(F.tcoutall,1))';
% total gear rotation angle
simu.gearrotateangleinp=linspace(0,cradle.gearcutterrela(end,1),size(F.tcinall,1))';
simu.gearrotateangleoutp=linspace(work.degconvex/2,cradle.gearcutterrela(end,1)+work.degconvex/2,size(F.tcoutall,1))';


% save csv
maxlen = max(length(simu.timeforcetotalinp), length(simu.timeforcetotaloutp));
pad = @(x) [x; zeros(maxlen - length(x), 1)];

T_forceconvex = table( ...
    pad(simu.timeforcetotalinp), pad(F.tcinall), pad(F.fcinall), pad(F.rcinall), ...
    pad(simu.timeforcetotaloutp), pad(F.tcoutall), pad(F.fcoutall), pad(F.rcoutall),...
    'VariableNames', {'Time1', 'TangentialForceIn', 'FeedForceIn', 'RadialForceIn',...
    'Time2', 'TangentialForceOut', 'FeedForceOut', 'RadialForceOut'});
% writetable(T_forceconvex,'force_convex_150x2_iso.csv'); 

t=simu.timeforcetotalinp;Fx=F.tcinall;Fy=F.fcinall;Fz=F.rcinall;