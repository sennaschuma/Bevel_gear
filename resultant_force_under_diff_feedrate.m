%% this file is for the coordinate transformation from RCD to tool
% read simulate files
T1=readtable('force_convex_150x2.0_iso.csv');
T2=readtable('force_convex_150x1.0_iso.csv');
T3=readtable('force_convex_150x0.5_iso.csv');
T4=readtable('force_concave_150x2.0_iso.csv');
T5=readtable('force_concave_150x1.0_iso.csv');
T6=readtable('force_concave_150x0.5_iso.csv');
myCellArray = {T1, T2, T3, T4, T5, T6};
length(myCellArray)
cutter.meshresotheta=deg2rad(0.2);

% red   = [0.6350 0.0780 0.1840];   % dark-ish red (MATLAB default-ish)
% blue  = [0.0000 0.4470 0.7410];   % dark-ish blue (MATLAB default)
% dark3 = [0.2500 0.2500 0.2500];   % dark gray (safe 3rd)
% colors=[red; blue; dark3; red; blue; dark3];

red = [1,0,0];
blue = [0,0,1];
green = [0,1,0];
colors = [red; blue; green; red; blue; green];

figure
hold on
for i=1:length(myCellArray)
    T=myCellArray{i};
    T.Properties.VariableNames
    timein=T.Time1;
    timeout=T.Time2;
    Ftcin=T.TangentialForceIn;
    Ftcout=T.TangentialForceOut;
    
    % give a phase shift between in blade force and out blade force
    n=0.1*pi/cutter.meshresotheta;
    zeroarray=zeros(n,1);
    T.TangentialForceOut=[zeroarray; T.TangentialForceOut(1:end-n)];
    T.FeedForceOut=[zeroarray; T.FeedForceOut(1:end-n)];
    T.RadialForceOut=[zeroarray; T.RadialForceOut(1:end-n)];
    % replace nan as zero
    T.TangentialForceIn(isnan(T.TangentialForceIn))=0;
    T.TangentialForceOut(isnan(T.TangentialForceOut))=0;
    T.FeedForceIn(isnan(T.FeedForceIn))=0;
    T.FeedForceOut(isnan(T.FeedForceOut))=0;
    T.RadialForceIn(isnan(T.RadialForceIn))=0;
    T.RadialForceOut(isnan(T.RadialForceOut))=0;
    % in, out together
    Ftctotal=T.TangentialForceIn+T.TangentialForceOut;
    Ffctotal=T.FeedForceIn+T.FeedForceOut;
    Frctotal=T.RadialForceIn+T.RadialForceOut;
    Fres=sqrt(Ftctotal.^2+Ffctotal.^2+Frctotal.^2);
    
    % force under different feedrates
    if i>3
        id=timein>-0.015;
        Fres(id)=0;
        plot(timein(timein<0),4.0*Fres(timein<0),'-','Color',colors(i,:));
    else
        plot(timein(timein>0),4.0*Fres(timein>0),'-','Color',colors(i,:));
    end

end
    ylabel('F_{res} (N)')
    % legend('Simulation')
    xlabel('Time (s)')
    xlim([-2 2])
    % ylim([-500 500])
    % ylim([-1000 1000])
    pbaspect([3,1,1])
    box on
    hold off
    grid minor