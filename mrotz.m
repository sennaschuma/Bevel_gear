function [X,Y,Z]=mrotz(X,Y,Z,ang)
[m,n]=size(X);

p=rotz(ang)*[reshape(X,1,[]);reshape(Y,1,[]);reshape(Z,1,[])];
X=reshape(p(1,:),m,n);
Y=reshape(p(2,:),m,n);
Z=reshape(p(3,:),m,n);
end