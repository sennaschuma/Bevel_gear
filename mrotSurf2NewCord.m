%% this function is to rotate 3-D surface to a posture defined by a original point and vector
%% the Z axis of the 3-D surface vector should be aligned with the Z axis of vector2
%% the Y axis of the 3-D surface vector should be aligned with the Y axis of vector2
%% the X axis of the 3-D surface vector should be aligned with the X axis of vector2

function [X1,Y1,Z1]=mrotSurf2NewCord(X,Y,Z,referp,vector, org, vector2)
% vector is 3D-unit vectors for coordinate system
% i.e. vector.x, vector.y, vector.z are three unit vectors
% referp=[* * *] is the reference point to the current X Y Z surface
% X,Y,Z is the m-by-n matrix in the current system (referp, vector)

% org is the target original point
% vector2 is 3D-unit vectors for coordinate system
% i.e. vector2.x, vector2.y, vector2.z are three unit vectors
% X1 Y1 Z1 is the m-by-n matrix in the new systme (org, vector2)




