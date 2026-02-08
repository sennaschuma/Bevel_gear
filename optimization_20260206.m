%% Adaptive feed control (flattened)主程序
clear; clc;
load 05000-05002-plunge-double-edge-fine-0414-right-rake.mat;

%% USER SETTINGS
Fcap = 400/4;   % [N]
tol  = 5;      % [N]
df   = 0.20;    % feed decrement
f0   = 1.00;    % initial feed guess

opts.maxIterPerStep = 500;
opts.f_max          = 1e2;
opts.verbose        = true;

% init cradle state for f0
% [cradle, cutterq, simu] = feedtocradleangle(f0, cradle, cutter, gear);  % <-- 统一顺序 (cradle,cutter,gear)
% cradle.whole = cradle.gearcutterrela(1);
% simu.gearcutterinall=linspace(0, cradle.gearcutterrela(1)/2, 0.2*pi/cutter.meshresotheta);
% simu.gearcutteroutall=linspace(cradle.gearcutterrela(1)/2, cradle.gearcutterrela(1), 0.2*pi/cutter.meshresotheta);
cradle.whole=0;
simu.gearcutterinall=[];simu.gearcutteroutall=[];
cutterq.number=0;
cradle.rotation=[0 deg2rad(36)];% convex roll
% cradle.rotation=[0 -deg2rad(36)];% concave roll

% init force containers
F.tcinall=[];F.tcoutall=[];F.fcoutall=[];F.rcoutall=[];
F.fcinall=[];F.rcinall=[];
feed = [];cradle.wholere=[];

f_prev = f0;

while cradle.whole < cradle.rotation(2)% convex
% while cradle.whole > cradle.rotation(2)% concave

    [f_cmd, Fi_peak, F, cradle, gear, cutter, cutterq, simu] = adaptiveFeedOneStep_Bisect( ...
        f_prev, Fcap, tol, opts, ...
        cradle, gear, cutter, cutter_center, machineset, cutter_axis_vector, cutterq, simu, F);

    f_prev = f_cmd;  % ✅ 下一步用上一点结果，迭代会少很多

    % 根据cradle angle生产周期, linspace
    cradle.in2out = cradle.gearcutterrela(1)/2;
    simu.gearcutterin = linspace(cradle.whole, cradle.whole + cradle.gearcutterrela(1), 0.2*pi/cutter.meshresotheta);
    simu.gearcutterout = linspace(cradle.whole, cradle.whole + cradle.gearcutterrela(1), 0.2*pi/cutter.meshresotheta);
    simu.gearcutterinall = [simu.gearcutterinall, simu.gearcutterin];
    simu.gearcutteroutall = [simu.gearcutteroutall, simu.gearcutterout];

    cradle.whole = cradle.whole + cradle.gearcutterrela(1);

    cradle.wholere = cat(1, cradle.wholere, cradle.gearcutterrela);
    feed = cat(1, feed, f_cmd);

    F.tcinall=cat(1,F.tcinall,F.tcin);   F.tcoutall=cat(1,F.tcoutall,F.tcout);
    F.rcinall=cat(1,F.rcinall,F.rcin);   F.rcoutall=cat(1,F.rcoutall,F.rcout);
    F.fcinall=cat(1,F.fcinall,F.fcin);   F.fcoutall=cat(1,F.fcoutall,F.fcout);
end

%% visualize
% % plot force
figure
hold on
plot(simu.gearcutterinall,F.tcinall,'b-')
plot(simu.gearcutteroutall,F.tcoutall,'r-')
hold off
pbaspect([3 1 1])
% xlim([-0.3 0])
set(gca,'fontsize',12)
legend('Outter blade','inner blade','location','northwest')

% maxlen = max(length(simu.timeforcetotalinm), length(simu.timeforcetotaloutm));
% pad = @(x) [x; zeros(maxlen - length(x), 1)];

T_forceconvex = table( ...
    simu.gearcutterinall', F.tcinall, F.fcinall, F.rcinall, ...
    simu.gearcutteroutall', F.tcoutall, F.fcoutall, F.rcoutall,...
    'VariableNames', {'Time1', 'TangentialForceIn', 'FeedForceIn', 'RadialForceIn',...
    'Time2', 'TangentialForceOut', 'FeedForceOut', 'RadialForceOut'});
writetable(T_forceconvex,'force_convex_150xfeed-36deg.csv'); % concave or convex

%% 调用程序
function [f_cmd, Fi_peak, F, cradle, gear, cutter, cutterq, simu] = adaptiveFeedOneStep_Bisect( ...
    f_init, Fcap, tol, opts, ...
    cradle, gear, cutter, cutter_center, machineset, cutter_axis_vector, cutterq, simu, F)

    % ---------- settings ----------
    if ~isfield(opts,'maxIterPerStep'), opts.maxIterPerStep = 50; end
    if ~isfield(opts,'f_max'),         opts.f_max = 1e2; end
    if ~isfield(opts,'f_min'),         opts.f_min = 1e-6; end
    % stopping tolerance for feed bisection
    if ~isfield(opts,'f_tol_rel'),     opts.f_tol_rel = 1e-6; end
    if ~isfield(opts,'f_tol_abs'),     opts.f_tol_abs = 1e-9; end
    if ~isfield(opts,'verbose'),       opts.verbose = false; end

    % ============================================================
    % IMPORTANT FIX:
    %   Freeze the plant/process state during trial evaluations.
    %   Otherwise, each evalFiOnce() call will mutate gear/cradle/F,
    %   and smaller tol => more trials => more state drift.
    %   We only COMMIT state once, after f_cmd is decided.
    % ============================================================
    cradle0 = cradle;
    gear0   = gear;
    cutter0 = cutter;
    cutterq0 = cutterq;
    simu0   = simu;
    F0      = F;

    % Evaluate Fi on frozen state only (no commit)
    evalFiFrozen = @(f) evalFiOnly(f, cradle0, gear0, cutter0, cutter_center, machineset, cutter_axis_vector, cutterq0, simu0, F0);

    % ---------- 1) evaluate at initial ----------
    f0  = min(max(f_init, opts.f_min), opts.f_max);
    Fi0 = evalFiFrozen(f0);

    % If already good enough
    margin0 = Fcap - Fi0;
    if (Fi0 <= Fcap) && (margin0 < tol)
        f_cmd = f0;
        % Commit state once
        [Fi_peak, F, cradle, gear, cutter, cutterq, simu] = evalFiOnce( ...
            f_cmd, cradle0, gear0, cutter0, cutter_center, machineset, cutter_axis_vector, cutterq0, simu0, F0);
        if opts.verbose
            fprintf('[OK-init] phi=%.6g f=%.6g Fi=%.6g margin=%.6g\n', cradle.gearcutterrela(1), f_cmd, Fi_peak, Fcap-Fi_peak);
        end
        return
    end

    % ---------- 2) bracket: find f_low (under cap) and f_high (over cap) ----------
    f_low  = f0;
    Fi_low = Fi0;

    if Fi0 > Fcap
        % need go DOWN to find a feasible low bound
        f_high = f0; Fi_high = Fi0;
        f_low  = max(opts.f_min, f_high/2); % 改到一半

        for k = 1:30
            Fi_low = evalFiFrozen(f_low);

            if Fi_low <= Fcap
                break
            end

            f_high = f_low;  Fi_high = Fi_low;
            f_low  = max(opts.f_min, f_low/2);

            if f_low <= opts.f_min
                % cannot find feasible
                f_cmd = opts.f_min;
                % Commit at f_min even if infeasible (so state advances consistently)
                [Fi_peak, F, cradle, gear, cutter, cutterq, simu] = evalFiOnce( ...
                    f_cmd, cradle0, gear0, cutter0, cutter_center, machineset, cutter_axis_vector, cutterq0, simu0, F0);
                warning('Cannot find feasible feed under Fcap. Returning f_min at phi=%.6g (Fi=%.6g).', cradle.gearcutterrela(1), Fi_peak);
                return
            end
        end

    else
        % need go UP to find an upper bound that exceeds cap
        f_high = f0; Fi_high = Fi0;

        for k = 1:30
            if Fi_high > Fcap
                break
            end

            f_low  = f_high;
            Fi_low = Fi_high;

            % exponential growth (fast)
            f_high = min(opts.f_max, max(f_high*2, f_high + 1e-3));
            Fi_high = evalFiFrozen(f_high);

            if f_high >= opts.f_max
                break
            end
        end

        % if still not exceeding cap, take the max found
        if Fi_high <= Fcap
            f_cmd = f_high;
            % Commit once
            [Fi_peak, F, cradle, gear, cutter, cutterq, simu] = evalFiOnce( ...
                f_cmd, cradle0, gear0, cutter0, cutter_center, machineset, cutter_axis_vector, cutterq0, simu0, F0);
            if opts.verbose
                fprintf('[UnderCap] phi=%.6g f=%.6g Fi=%.6g (never exceeded cap)\n', cradle.gearcutterrela(1), f_cmd, Fi_peak);
            end
            return
        end
    end

    % Now we have: Fi(f_low) <= Fcap and Fi(f_high) > Fcap (ideally)

    % ---------- 3) bisection ----------
    f_best  = f_low;
    Fi_best = Fi_low;

    for iter = 1:opts.maxIterPerStep
        f_mid = 0.5*(f_low + f_high);

        Fi_mid = evalFiFrozen(f_mid);

        if Fi_mid <= Fcap
            f_best  = f_mid;
            Fi_best = Fi_mid;
            f_low   = f_mid;
        else
            f_high  = f_mid;
        end

        margin = Fcap - Fi_best;
        if (margin >= 0) && (margin < tol)
            break
        end

        if (f_high - f_low) <= max(opts.f_tol_abs, opts.f_tol_rel * max(1, f_high))
            break
        end
    end

    f_cmd   = f_best;
    % Commit state once at decided feed
    [Fi_peak, F, cradle, gear, cutter, cutterq, simu] = evalFiOnce( ...
        f_cmd, cradle0, gear0, cutter0, cutter_center, machineset, cutter_axis_vector, cutterq0, simu0, F0);

    if opts.verbose
        fprintf('[BIS] phi=%.6g f=%.6g Fi=%.6g margin=%.6g\n', ...
            cradle.gearcutterrela(1), f_cmd, Fi_peak, Fcap-Fi_peak);
    end
end

function Fi = evalFiOnly(f, cradle, gear, cutter, cutter_center, machineset, cutter_axis_vector, cutterq, simu, F)
    % Evaluate Fi without committing any state outside.
    [Fi, ~, ~, ~, ~, ~, ~] = evalFiOnce( ...
        f, cradle, gear, cutter, cutter_center, machineset, cutter_axis_vector, cutterq, simu, F);
end

function [Fi, F, cradle, gear, cutter, cutterq, simu] = evalFiOnce( ...
    f, cradle, gear, cutter, cutter_center, machineset, cutter_axis_vector, cutterq, simu, F)

    [cradle, cutterq, simu] = feedtocradleangle(f, cradle, cutter, gear, simu);

    [F, gear, cutter] = myCuttingSimulationForce( ...
        cradle, gear, cutter, cutter_center, machineset, cutter_axis_vector, cutterq, simu, F);

    % pad to same length
    Ltar = round(0.2*pi/cutter.meshresotheta);
    F = fillNoCutToLength(F, Ltar);

    % shift out-blade
    nshift = round(0.1*pi/cutter.meshresotheta);
    F = phaseShiftOutBlade(F, nshift);

    Ft = F.tcin + F.tcout;
    Ff = F.fcin + F.fcout;
    Fr = F.rcin + F.rcout;
    force_t = sqrt(Ft.^2 + Ff.^2 + Fr.^2);

    Fi = max(abs(force_t(:)));
end

function [cradle, cutterq, simu]=feedtocradleangle(f0, cradle, cutter, gear, simu)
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

%% generate  ucg
% import rolling condition, roll direction from heel to toe
% cradle.rotation=[0 deg2rad(18)];% convex
cradle.rotation=[0 -deg2rad(18)];% concave

% resolution of roll, period of a blade in one rotation
work.degconvex=work.rotatespeed*simu.timeres/10;% convex
work.degconvex=-work.rotatespeed*simu.timeres/10;% concave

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
    Xi=griddata(reshape(cutter.Y,[],1),reshape(cutter.Z,[],1),reshape(cutter.X,[],1),...
        gear.Y,gear.Z);

    index=find(gear.X>Xi);
    indexin=find(gear.X>Xiin);
    indexout=setdiff(index,indexin);% the left part in index except indexin

    gear.NewX=gear.X;
    gear.NewX(index)=Xi(index);

    %% Draw chip 
    XW_bef=gear.X;XW_aft=gear.NewX;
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
    
%%  draw fix the cut position 
     % reverse gear back  
     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,-rad2deg(cradle.gearcutterrela(1)));
     [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,-rad2deg(cradle.gearcutterrela(1)));
     [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,-rad2deg(cradle.gearcutterrela(1)));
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

    [F,s,dA,edge]=cal_chip_profile_incline_seperate_edge_iso(XW_aft,XW_bef,indexin,indexout,gear,cutter,edge,machineset,simu, F);

     % return to gear cut position  
     [gear.X,gear.Y,gear.Z]=mrotz(gear.X,gear.Y,gear.Z,rad2deg(cradle.gearcutterrela(1)));
     [XW_aft,gear.aY,gear.aZ]=mrotz(XW_aft,gear.aY,gear.aZ,rad2deg(cradle.gearcutterrela(1)));
     [XW_bef,gear.cY,gear.cZ]=mrotz(XW_bef,gear.cY,gear.cZ,rad2deg(cradle.gearcutterrela(1)));
     [DX,gear.bY,gear.bZ]=mrotz(DX,gear.bY,gear.bZ,rad2deg(cradle.gearcutterrela(1)));
     [cutter.X,cutter.Y,cutter.Z]=mrotz(cutter.X,cutter.Y,cutter.Z,rad2deg(cradle.gearcutterrela(1)));
     [cutter_center(1),cutter_center(2),cutter_center(3)]=mrotz(cutter_center(1),...
         cutter_center(2),cutter_center(3),rad2deg(cradle.gearcutterrela(1)));  
    % ==========================

end
%% Fill non cut period.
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
%% phase shift between in and out blade
function F = phaseShiftOutBlade(F, nshift)
    nshift = max(0, min(nshift, numel(F.tcout))); % clamp
    z = zeros(nshift,1);

    F.tcout = [z; F.tcout(1:end-nshift)];
    F.fcout = [z; F.fcout(1:end-nshift)];
    F.rcout = [z; F.rcout(1:end-nshift)];
end