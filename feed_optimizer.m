% 主程序， 需要调用mySimFun->仿真， adaptive feed程序
Fmax_allow = 400;     % N
f_init     = 1;       % rev/min

% setting parameters
cutterq.num = 10;
cutterq.rotatespeed = 150*0.10472;% suggested by the KHK gear,rad/s, 100,200,500

% work rotate speed ?->cradle rotate speed, 10 or 1
work.rotatespeed = feed*0.10472; % rad/s

% resolution of time, period per cutter rot
simu.timeres=2*pi/cutterq.rotatespeed;%s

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

% set a loop for generating steps
for iroll=2:length(cradle.gearcutterrela)
    [f_best, out] = adaptive_feed(@mySimFun, Fmax_allow, f_init, ...
        'ForceMargin', 0.02, ...   % 2% safety margin
        'TolRel', 1e-3, ...
        'Verbose', true);
    
    fprintf('Best feed = %.6g, peak force = %.6g (cap %.6g)\n', ...
        f_best, out.Fpeak_best, out.Fcap);
end

% visualize
plot(out.t, out.F); xlabel('t'); ylabel('Force'); grid on;

% load optimized_feed_trial.mat

