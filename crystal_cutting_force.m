%% This file is to build a model of orthogonal cutting for LPBF BCC metal including crytallographic anisotropy
% plane strain at workpiece coordinate system
% shear angle
cut.shearangle=deg2rad(24);
epsilonw=0.5*gam*[-sin(2*cut.shearangle), cos(2*cut.shearangle), 0;...
                cos(2*cut.shearangle), sin(2*cut.shearangle), 0;...
                0 0 1];
% plane strain at crystal coordinate
epsilonc=

% incremental plastic work
% coefficient A1~A5
dW=-A1*epsilonc(1,1)+A2*
