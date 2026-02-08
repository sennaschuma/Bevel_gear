%% this function is to rotate 3-D surface around a specific vector by given degree

function [X,Y,Z]=mrotvector2(X,Y,Z,org,ang,vector)
% X,Y,Z is the m-by-n matrix
% ang is rotation angle in degree
% vector the 3D-unit vector
X=X-org(1);
Y=Y-org(2);
Z=Z-org(3);

vector=reshape(vector,1,[]);
%
[rows,cols] = size(X);
for i = 1:rows
    for j = 1:cols
        p = [X(i,j),Y(i,j),Z(i,j)];
        p1 = rotateVector(p,vector,ang);
        X(i,j) = p1(1);
        Y(i,j) = p1(2);
        Z(i,j) = p1(3);
    end
end


X=X+org(1);
Y=Y+org(2);
Z=Z+org(3);
end


function P1 = rotateVector(P,V,theta)
% this function is to rotate any vector around a specific vector by a given degree
% P--any 3D vector (x,y,z)
% V--the specific vector (x,y,z)
% theta--rotate angle (default unit:degree)

theta = theta / 180 * pi;

% build a coordinate system(u,v,w)
u = V./norm(V);
v = cross(u,P)./norm(cross(u,P));
w = cross(u,v);
Q = [u;v;w];

% solve the digital number accuracy problem
epsilon = 1e-10;
costheta = cos(theta);
if (abs(costheta - round(costheta)) < epsilon)
    costheta = round(costheta);
end  
sintheta = sin(theta);
if (abs(sintheta - round(sintheta)) < epsilon)
    sintheta = round(sintheta);
end  

T = [1,0,0;0,costheta,-sintheta;0,sintheta,costheta];

P1 = (Q'*T*Q*P')';
end