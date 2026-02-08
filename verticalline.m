function [P1,midvec]=verticalline(P0,A,B)

% Direction vector of AB
AB = B - A;

% v = edge_normal;
v=[0,0,1];
if all(cross(AB, v) == 0)
    v = [0, 1, 0];  % fallback in case AB is along z-axis
end

% Get a perpendicular vector via cross product
perp_dir = cross(AB, v);
perp_dir = perp_dir / norm(perp_dir);  % normalize

% Define the length of the vertical line (say, 5 units in both directions)
BP=B-P0;
len = dot(BP,perp_dir)/dot(perp_dir,perp_dir);
P1 = B - len * perp_dir;
midvec=P1-B;

end