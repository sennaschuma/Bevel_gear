%% Adaptive feed control (per the flowchart)
%  Loop: set initial feed f -> run cutting simulation (cradle angle + force Fi)
%  If (Fcap - Fi) < tol  AND Fi <= Fcap  => accept and end
%  Else f = f - df and repeat

clear; clc;

% cutting simu
% plunge_cut;
load 05000-05002-plunge-double-edge-fine-0414-right-rake.mat;

%% USER SETTINGS
Fcap = 400/4;      % [N] force capacity (your target upper limit)
tol  = 10;       % [N] tolerance band below Fcap
df   = 0.20;    % feed decrement step (same unit as your feed)
f0   = 2.00;     % initial feed guess (should be "high enough")
% initial cradle
[cradle,cutterq,simu] = feedtocradleangle(f0, cradle, gear, cutter);
cradle.whole=cradle.gearcutterrela(1);
%%
opts.maxIterPerStep = 500;
opts.f_min          = 1e-4;  % minimum allowed feed
opts.verbose        = true;

% parameters out of generating loop
% initial force
F.tcinall=[];F.tcoutall=[];F.fcoutall=[];F.rcoutall=[];
F.fcinall=[];
F.rcinall=[];

feed = [];
%% Hook your existing simulation here:
% Must return the force time history (vector) for ONE cradle-angle step (or segment).
% If your simulation ignores phi, just ignore the input.
simFcn = @(cradle,gear,cutter,cutter_center,machineset,cutter_axis_vector,cutterq,simu, F) ...
    myCuttingSimulationForce(cradle,gear,cutter,cutter_center,machineset,cutter_axis_vector,cutterq,simu, F);  % <-- YOU implement below

tic
%% Run adaptive feed schedule
while cradle.whole < cradle.rotation(2)/10
    % update gear/cutter/cradle
    [f_cmd, Fi_peak, F, cradle, gear, cutter] = adaptiveFeedSchedule(cradle, f0, df, Fcap, F, tol, simFcn, opts, gear,cutter,cutter_center,machineset,cutter_axis_vector,cutterq,simu);
    [cradle, cutterq, simu] = feedtocradleangle(f_cmd, cradle, gear, cutter);
    cradle.whole=cradle.whole+cradle.gearcutterrela(1);

    feed = cat(1, feed, f_cmd);
    % cat force
    F.tcinall=cat(1,F.tcinall,F.tcin);F.tcoutall=cat(1,F.tcoutall,F.tcout);
    F.rcinall=cat(1,F.rcinall,F.rcin);F.rcoutall=cat(1,F.rcoutall,F.rcout);
    F.fcinall=cat(1,F.fcinall,F.fcin);F.fcoutall=cat(1,F.fcoutall,F.fcout);
end
toc

% figure
% plot(F.tcinall(:))
% hold on
% plot(F.tcoutall(:))
% hold off

% % combine the force of each feed
% % fill the no cut period
% nocutin=nan(0.2*pi/cutter.meshresotheta-length(F.tcin),1);
% nocutout=nan(0.2*pi/cutter.meshresotheta-length(F.tcout),1);
% % cat in all matrix, consider in time series
% F.tcinall=cat(1,F.tcinall,[F.tcin;nocutin]);
% F.fcinall=cat(1,F.fcinall,[F.fcin;nocutin]);
% F.rcinall=cat(1,F.rcinall,[F.rcin;nocutin]);
% F.tcoutall=cat(1,F.tcoutall,[F.tcout;nocutout]);
% F.fcoutall=cat(1,F.fcoutall,[F.fcout;nocutout]);
% F.rcoutall=cat(1,F.rcoutall,[F.rcout;nocutout]);
% % cat contact area
% dA.intotal=cat(1,dA.intotal,[dA.int;nocutin]);
% dA.outtotal=cat(1,dA.outtotal,[dA.outt;nocutout]);
% 
% %% visualize
% % total time
% simu.timeforcetotalinm=linspace(simu.timeout2in,-simu.timeres*iroll/cutterq.num,size(F.tcinall,1))';
% simu.timeforcetotaloutm=linspace(0,-simu.timeres*iroll/cutterq.num+simu.timeout2in,size(F.tcinall,1))';
% % total gear rotation angle
% simu.gearrotateangleinm=linspace(work.degconvex/2,cradle.gearcutterrela(iroll),size(F.tcinall,1))';
% simu.gearrotateangleoutm=linspace(0,cradle.gearcutterrela(iroll)-work.degconvex/2,size(F.tcinall,1))';

% % Quick check plots
% figure; plot(phi, f_cmd, 'LineWidth', 1.5); grid on;
% xlabel('Cradle angle'); ylabel('Feed command f'); title('Adaptive feed schedule');
% 
% figure; plot(phi, Fi_peak, 'LineWidth', 1.5); grid on;
% xlabel('Cradle angle'); ylabel('Peak cutting force Fi'); title('Resulting peak force (should be near Fcap)');
% 
% disp(logTbl(1:min(10,height(logTbl)),:));

%% ===================== LOCAL FUNCTIONS =====================

function [f_cmd, Fi_peak, F, cradle, gear, cutter] = adaptiveFeedSchedule(cradle, f0, df, Fcap, F, tol, simFcn, opts, gear,cutter,cutter_center,machineset,cutter_axis_vector,cutterq,simu)
    f_prev = f0;
    % Use previous step feed as the initial guess (smooth schedule)
    f_init_i = f_prev;

    [f_i, Fi_i, F, it, cradle, gear, cutter] = findFeedOneStep(f_init_i, df, Fcap, F, tol, cradle, simFcn, opts,gear,cutter,cutter_center,machineset,cutter_axis_vector, cutterq,simu);

    f_cmd   = f_i;
    Fi_peak = Fi_i;
    iterUsed= it;
    margin  = Fcap - Fi_i;

    logTbl = [];
    % logTbl = table((1:n)', cradle.gearcutterrela(1), f_cmd, Fi_peak, margin, iterUsed, ...
    %     'VariableNames', {'idx','cradleAngle','feed','Fi_peak','Fcap_minus_Fi','iters'});
end

function [f, Fi, F, iter, cradle, gear, cutter] = findFeedOneStep(f0, df, Fcap, F, tol, cradle, simFcn, opts, gear,cutter,cutter_center,machineset,cutter_axis_vector,cutterq,simu)
    f = f0;

    for iter = 1:opts.maxIterPerStep
        [F, gear, cutter] = simFcn(cradle,gear,cutter,cutter_center,machineset,cutter_axis_vector,cutterq,simu,F); % generate cutting force
        % fill the no cut period
        nocutin=zeros(0.2*pi/cutter.meshresotheta-length(F.tcin),1);
        nocutout=zeros(0.2*pi/cutter.meshresotheta-length(F.tcout),1);
        % cat in all matrix, consider in time series
        F.tcin=[F.tcin;nocutin];        F.tcout=[F.tcout;nocutout];
        F.fcin=[F.fcin;nocutin];        F.fcout=[F.fcout;nocutout];
        F.rcin=[F.rcin;nocutin];        F.rcout=[F.rcout;nocutout];
        
        % give a phase shift between in blade force and out blade force
        n=0.1*pi/cutter.meshresotheta;
        zeroarray=zeros(n,1);
        F.tcout=[zeroarray; F.tcout(1:end-n)];
        F.fcout=[zeroarray; F.fcout(1:end-n)];
        F.rcout=[zeroarray; F.rcout(1:end-n)];
        % in, out together
        Ftctotal=F.tcin + F.tcout;
        Ffctotal=F.fcin + F.fcout;
        Frctotal=F.rcin + F.rcout;
        force_t=sqrt(Ftctotal.^2+Ffctotal.^2+Frctotal.^2);

        % Peak force definition (edit if you want RMS, mean envelope, etc.)
        Fi = max(abs(force_t(:)));

        % Flowchart condition: (Fcap - Fi) < tol, but must also be BELOW cap
        margin = Fcap - Fi;
        isOK = (Fi <= Fcap) && (margin < tol);

        if isOK
            if opts.verbose
                fprintf('[OK] phi=%.6g, f=%.6g, Fi=%.6g, margin=%.6g, it=%d\n', cradle.gearcutterrela(1), f, Fi, margin, iter);
            end
            return;
        end

        % Not OK -> reduce feed: f = f - df
        f = f - df;
        [cradle,cutterq,simu] = feedtocradleangle(f, cradle,cutter,gear); % create cradle angle

        if f <= opts.f_min
            warning('Feed hit f_min at phi=%.6g. Returning f_min; Fi=%.6g (may still exceed Fcap).', cradle.gearcutterrela(1), Fi);
            f = opts.f_min;
            return;
        end
    end

    warning('Max iterations reached at phi=%.6g. Returning last f=%.6g, Fi=%.6g.', cradle.gearcutterrela(1), f, Fi);
end

function [cradle, cutterq, simu]=feedtocradleangle(f0, cradle, cutter, gear)
% Cradle-angle samples (if you want a feed schedule across the generating process)
% setting parameters
cutterq.num = 10;
cutterq.rotatespeed = 150*0.10472;% suggested by the KHK gear,rad/s, 100,200,500

% work rotate speed ?->cradle rotate speed, 10 or 1
work.rotatespeed = f0*0.10472; % rad/s

% resolution of time, period per cutter rot
simu.timeres=2*pi/cutterq.rotatespeed;%s

% % time period edge rotate one mesh
simu.timecuttermesh=cutter.meshresotheta/cutterq.rotatespeed;
simu.timeout2in=simu.timeres/cutterq.num/2;
simu.timemeshnum=simu.timeout2in/simu.timecuttermesh;

% force matrix
% 单数是in blade，双数out blade
% simu.timeforce=simu.timecuttermesh:simu.timecuttermesh:simu.timeres;
simu.timeforceone=(simu.timecuttermesh:simu.timecuttermesh:simu.timemeshnum*simu.timecuttermesh)';

%% generate convex ucg
% import rolling condition, roll direction from heel to toe
cradle.rotation=[0 deg2rad(18)];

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

% gear and cradle angle, save in cradle.gearcutterrela
gearanglei=cradle.gearangle+work.degconvex;

% limit gearanglei inside the rotation range, ...
cradle.cutteranglei=cradle.cutterangleix+cradle.C./cradle.sixcof*[gearanglei gearanglei^2 gearanglei^3 gearanglei^4 gearanglei^5 gearanglei^6]';
cradle.gearcutterrela=[gearanglei,cradle.cutteranglei];

end

function [F, gear, cutter] = myCuttingSimulationForce(cradle,gear,cutter,cutter_center,machineset,cutter_axis_vector,cutterq,simu, F)
    % ==========================
    % REPLACE THIS WITH YOUR CODE
    % rolling
    [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,rad2deg(cradle.gearcutterrela(1)));
    % edge at (i-1)th position
    [n,m]=size(cutter.X);

    % edge size n*3m;
    edge_ori=[reshape(cutter.X,[],1),reshape(cutter.Y,[],1),reshape(cutter.Z,[],1)];
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint,rad2deg(cradle.gearcutterrela(2)), ...
                                            cradle.vector);


    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
            rad2deg(cradle.gearcutterrela(2)),cradle.vector);  
    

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
    % gear.NewXin=gear.X;gear.NewXout=gear.X;
    gear.NewX(index)=Xi(index);
    % gear.NewXin(indexin)=Xiin(indexin);
    % gear.NewXout(indexout)=Xiout(indexout);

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
    % gear.Z(gear.Z<gearzmin)=NaN;
    
%%  draw fix the cut position 
     % reverse gear back  
     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,-rad2deg(cradle.gearcutterrela(1)));
     [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,-rad2deg(cradle.gearcutterrela(1)));
     [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,-rad2deg(cradle.gearcutterrela(1)));
     % [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,-rad2deg(cradle.gearcutterrela(iroll,1)));
     [cutter.X,cutter.Y,cutter.Z]=mrotz(cutter.X,cutter.Y,cutter.Z,-rad2deg(cradle.gearcutterrela(1)));
     [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotz(cutter_center(1),...
         cutter_center(2),cutter_center(3),-rad2deg(cradle.gearcutterrela(1)));  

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
     % normal vector of the edge, ~(s,u)
     edge.move3=reshape(edge_move,n,m,3);
     edge.normal=zeros(n,m,3);
     for ix=1:n
             v1=squeeze(edge.move3(ix,round(m/2),:)-edge.move3(ix,1,:));
             v2=squeeze(edge.move3(ix,end,:)-edge.move3(ix,1,:));
             edgen=normr(cross(v1/norm(v1),v2/norm(v2))')';
             edge.normal(ix,:,:)=repmat(reshape(edgen,[1,1,3]),[1,m,1]);
     end


%      %% force , ucg and M in one rot
    [F,s,dA,edge]=cal_chip_profile_incline_seperate_edge_iso(XW_aft,XW_bef,indexin,indexout,gear,cutter,edge,machineset,simu, F);
    % [F,s,dA,edge,M,Hv]=cal_chip_profile_incline_seperate_edge(XW_aft,XW_bef,indexin,indexout,gear,cutter,edge,machineset,simu,F,dA);
    % cal_chip_profile_incline_seperate_edge;

     % return to gear cut position  
     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,rad2deg(cradle.gearcutterrela(1)));
     [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,rad2deg(cradle.gearcutterrela(1)));
     [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,rad2deg(cradle.gearcutterrela(1)));
     [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,rad2deg(cradle.gearcutterrela(1)));
     [cutter.X,cutter.Y,cutter.Z]=mrotz(cutter.X,cutter.Y,cutter.Z,rad2deg(cradle.gearcutterrela(1)));
     [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotz(cutter_center(1),...
         cutter_center(2),cutter_center(3),rad2deg(cradle.gearcutterrela(1)));  


     % reverse cutter back (disable to see finished position)     
    [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint, ...
                                            -1*rad2deg(cradle.gearcutterrela(2)), ...
                                            cradle.vector);

    [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
        -rad2deg(cradle.gearcutterrela(2)),cradle.vector);

     % reverse gear back  (disable to see finished position)
     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,-rad2deg(cradle.gearcutterrela(1)));
     [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,-rad2deg(cradle.gearcutterrela(1)));
     [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,-rad2deg(cradle.gearcutterrela(1)));
     [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,-rad2deg(cradle.gearcutterrela(1))); 

    % ==========================

end