clc;
clear;
close all;



%%
org=[0 0 0];
x=-5:0.1:5;
y=x;

[X,Y]=meshgrid(x,y);

Z=X*0+org(1);
X=X+org(2);
Y=Y+org(3);




figure(1);hold on;
surf(X,Y,Z);axis equal

ang=20;%deg
vector=[1 1 0];
vector=vector/norm(vector);
[X1,Y1,Z1]=mrotvector2(X,Y,Z,org,ang,vector);
surf(X1,Y1,Z1);axis equal
quiver3(org(1),org(2),org(3),vector(1),vector(2),vector(3));



view(3);
shading interp