%% Adaptive feed control (flattened)
clear; clc;
load 05000-05002-plunge-double-edge-fine-0414-right-rake.mat;

%% USER SETTINGS
Fcap = 400/4;   % [N]
tol  = 10;      % [N]
df   = 0.20;    % feed decrement
f0   = 1.00;    % initial feed guess

opts.maxIterPerStep = 500;
opts.f_max          = 1e2;
opts.verbose        = true;

% init cradle state for f0
[cradle, cutterq, simu] = feedtocradleangle(f0, cradle, cutter, gear);  % <-- 统一顺序 (cradle,cutter,gear)
cradle.whole = cradle.gearcutterrela(1);

% init force containers
F.tcinall=[];F.tcoutall=[];F.fcoutall=[];F.rcoutall=[];
F.fcinall=[];F.rcinall=[];
feed = [];

tic
while cradle.whole < cradle.rotation(2) % restrit cradle angle range

    % === one phi-step adaptive feed ===
    [f_cmd, Fi_peak, F, cradle, gear, cutter, cutterq, simu] = adaptiveFeedOneStep( ...
        f0, df, Fcap, tol, opts, ...
        cradle, gear, cutter, cutter_center, machineset, cutter_axis_vector, cutterq, simu, F);

    % advance to next step (use accepted feed)
    [cradle, cutterq, simu] = feedtocradleangle(f_cmd, cradle, cutter, gear);
    cradle.whole = cradle.whole + cradle.gearcutterrela(1);

    feed = cat(1, feed, f_cmd);

    % cat force
    F.tcinall=cat(1,F.tcinall,F.tcin);   F.tcoutall=cat(1,F.tcoutall,F.tcout);
    F.rcinall=cat(1,F.rcinall,F.rcin);   F.rcoutall=cat(1,F.rcoutall,F.rcout);
    F.fcinall=cat(1,F.fcinall,F.fcin);   F.fcoutall=cat(1,F.fcoutall,F.fcout);
end
toc
% Plot the forces
figure
plot(F.tcinall(:), 'b-', 'DisplayName', 'Cutting In Forces');
hold on
plot(F.tcoutall(:), 'r-', 'DisplayName', 'Cutting Out Forces');
xlabel('Time Steps');
ylabel('Force (N)');
title('Cutting Forces Over Time');
legend show
hold off
axis tight

fprintf('tcinall: size=%s, nan=%d, max=%.3g\n', ...
    mat2str(size(F.tcinall)), ...
    sum(isnan(F.tcinall)), ...
    max(F.tcinall,[],'omitnan'));

fprintf('tcoutall: size=%s, nan=%d, max=%.3g\n', ...
    mat2str(size(F.tcoutall)), ...
    sum(isnan(F.tcoutall)), ...
    max(F.tcoutall,[],'omitnan'));


function [f_cmd, Fi_peak, F, cradle, gear, cutter, cutterq, simu] = adaptiveFeedOneStep( ...
    f_init, df, Fcap, tol, opts, ...
    cradle, gear, cutter, cutter_center, machineset, cutter_axis_vector, cutterq, simu, F)

    f = f_init;

    for iter = 1:opts.maxIterPerStep
        [cradle, cutterq, simu] = feedtocradleangle(f, cradle, cutter, gear);
        % run your cutting simulation (one step)
        [F, gear, cutter] = myCuttingSimulationForce( ...
            cradle, gear, cutter, cutter_center, machineset, cutter_axis_vector, cutterq, simu, F);

        % ---- unify length (fill no-cut) ----
        Ltar = round(0.2*pi/cutter.meshresotheta);  % target length
        F = fillNoCutToLength(F, Ltar);

        % ---- phase shift out-blade ----
        nshift = round(0.1*pi/cutter.meshresotheta);
        F = phaseShiftOutBlade(F, nshift);

        % ---- total force magnitude ----
        Ft = F.tcin + F.tcout;
        Ff = F.fcin + F.fcout;
        Fr = F.rcin + F.rcout;
        force_t = sqrt(Ft.^2 + Ff.^2 + Fr.^2);

        Fi = max(abs(force_t(:)));
        margin = Fcap - Fi;
        isOK = (Fi <= Fcap) && (margin < tol);

        if isOK
            if opts.verbose
                fprintf('[OK] phi=%.6g, f=%.6g, Fi=%.6g, margin=%.6g, it=%d\n', ...
                    cradle.gearcutterrela(1), f, Fi, margin, iter);
            end
            f_cmd   = f;
            Fi_peak = Fi;
            return;
        end

        % not OK -> reduce feed and update cradle for next try
        f = f + df;

        if f >= opts.f_max
            warning('Feed hit f_min at phi=%.6g. Returning f_min; Fi=%.6g (may still exceed Fcap).', ...
                cradle.gearcutterrela(1), Fi);
            f = opts.f_max;
            f_cmd   = f;
            Fi_peak = Fi;
            return;
        end

    end

    warning('Max iterations reached at phi=%.6g. Returning last f=%.6g, Fi=%.6g.', ...
        cradle.gearcutterrela(1), f, Fi);

    f_cmd   = f;
    Fi_peak = Fi;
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


    %  % reverse cutter back (disable to see finished position)     
    % [cutter.X,cutter.Y,cutter.Z]=mrotvector2(cutter.X,cutter.Y,cutter.Z,cradle.centerpoint, ...
    %                                         -1*rad2deg(cradle.gearcutterrela(2)), ...
    %                                         cradle.vector);
    % 
    % [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotvector2(cutter_center(1),cutter_center(2),cutter_center(3),cradle.centerpoint,...
    %     -rad2deg(cradle.gearcutterrela(2)),cradle.vector);
    % 
    %  % reverse gear back  (disable to see finished position)
    %  [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,-rad2deg(cradle.gearcutterrela(1)));
    %  [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,-rad2deg(cradle.gearcutterrela(1)));
    %  [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,-rad2deg(cradle.gearcutterrela(1)));
    %  [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,-rad2deg(cradle.gearcutterrela(1))); 
    % 
    % ==========================

end
function F = fillNoCutToLength(F, Ltar)
    % Pad each channel to Ltar (if shorter). If longer, keep as-is.
    F = padOne(F, 'tcin',  Ltar);
    F = padOne(F, 'tcout', Ltar);
    F = padOne(F, 'fcin',  Ltar);
    F = padOne(F, 'fcout', Ltar);
    F = padOne(F, 'rcin',  Ltar);
    F = padOne(F, 'rcout', Ltar);

    function F = padOne(F, field, Ltar)
        v = F.(field);
        if numel(v) < Ltar
            F.(field) = [v; zeros(Ltar-numel(v),1)];
        end
    end
end

function F = phaseShiftOutBlade(F, nshift)
    nshift = max(0, min(nshift, numel(F.tcout))); % clamp
    z = zeros(nshift,1);

    F.tcout = [z; F.tcout(1:end-nshift)];
    F.fcout = [z; F.fcout(1:end-nshift)];
    F.rcout = [z; F.rcout(1:end-nshift)];
end