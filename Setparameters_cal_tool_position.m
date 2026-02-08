%% Cutter位置を計算する関数, pitchx, pitchy, pitchz is the cutter position at x,y,z axis
gear.thickness=gear.facewidth*cos(deg2rad(gear.pitchangle));
midpoint=-0.5*gear.thickness;
% % cutter position before calculate sliding base
% gear.pitchZ=midpoint;
% gear.pitchX=(machineset.mountingdistance-(gear.addendum+gear.dedendum)*sin(deg2rad(gear.pitchangle))...
%         +machineset.machinecentercrosspoint+midpoint)*tan(-machineset.machinerootangle);
gear.pitchX=gear.meanpitchdia/2-cutter.tipdia/2*sin(deg2rad(gear.helixangle))*sin(-machineset.machinerootangle);
gear.pitchZ=cutter.tipdia/2*sin(deg2rad(gear.helixangle))*cos(machineset.machinerootangle)+midpoint;
% [gear.pitchX, gear.pitchZ]=Roty(gear.pitchX,gear.pitchZ,-45);% 逆时针是负角
% gear.pitchX=gear.pitchX+machineset.slidingbase;
% gear.pitchZ=gear.pitchZ+cutter.tipdia/2*sin(deg2rad(gear.helixangle))-0.5*gear.facewidth;% pitch plane
% [gear.pitchX, gear.pitchZ]=Roty(gear.pitchX,gear.pitchZ,45);
% gear.pitchX=17.43;gear.pitchZ=14.38;
gear.pitchY = cutter.tipdia/2*cos(deg2rad(gear.helixangle));

function [X,Z]=Roty(x,z,deg)
Angle=deg2rad(deg);
X=x*cos(Angle)-z*sin(Angle);
Z=x*sin(Angle)+z*cos(Angle);
end
