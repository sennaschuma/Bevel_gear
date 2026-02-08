function [X,Y,Z]=mroty(X,Y,Z,ang)
[m,n]=size(X);
if m>0
    p=roty(ang)*[reshape(X,1,[]);reshape(Y,1,[]);reshape(Z,1,[])];
    X=reshape(p(1,:),m,n);
    Y=reshape(p(2,:),m,n);
    Z=reshape(p(3,:),m,n);
else
    X=[];
end
end