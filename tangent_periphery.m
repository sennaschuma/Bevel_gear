function [vec_tan,vAA] = tangent_periphery(AP,BP,vB)
% AP,pointsnum*3
% 1) Compute the parameter t0 for the foot of the perpendicular
% AP=edge_move';vB=[1;1;1];BP=[0;0;0]
AP=AP';
t0 = dot((AP - BP), repmat(vB,1,size(AP,2)))./ dot(vB, vB);

% 2) Compute the foot FP on line B, cutter axis
FP = BP + t0 .* vB;

% 3) Compute direction of line A (from FP to AP)
vA = AP - FP;  % This is perpendicular to vB, length=edge.diameter
vAA=2*vecnorm(vA,2,1);
% 4) Parametric form of line A:
%    A(s) = FP + s * vA
%         = FP + s * (AP - FP)

% For reference, let's store these in variables
% A0 = FP;        % starting point of line A (the foot)
vec_tan=cross(vA,repmat(vB,1,size(AP,2)));
vec_tan=normr(vec_tan');

end
