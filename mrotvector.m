function [X,Y,Z]=mrotvector(X,Y,Z,ang,vector)
% rodrigues formula
[m,n]=size(X);
ang=deg2rad(ang);
% rotationVector = ang * vector;

rotationMatrix = [cos(ang)+vector(1)^2*(1-cos(ang)),vector(1)*vector(2)*(1-cos(ang))-vector(3)*sin(ang),vector(1)*vector(3)*(1-cos(ang))+vector(2)*sin(ang);
                  vector(1)*vector(2)*(1-cos(ang))+vector(3)*sin(ang), cos(ang)-vector(2)^2*(1-cos(ang)), vector(2)*vector(3)*(1-cos(ang))-vector(1)*sin(ang);
                  vector(1)*vector(3)*(1-cos(ang))-vector(2)*sin(ang),vector(2)*vector(3)*(1-cos(ang))+vector(1)*sin(ang),cos(ang)+vector(3)^2*(1-cos(ang))];

p=rotationMatrix*[reshape(X,1,[]);reshape(Y,1,[]);reshape(Z,1,[])];
X=reshape(p(1,:),m,n);
Y=reshape(p(2,:),m,n);
Z=reshape(p(3,:),m,n);
end