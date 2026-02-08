%% moving heat source model based on symbolic integral method
function [r]=km_model(x,y,z,xh,yh,zh,depth,cut) % distance from heat source to target point (x,y,z) 
% l, the shear(rubbing) heat source length
syms l;
deltax=x-xh;deltay=y-yh;deltaz=z-zh;
% deltax=0.1;deltay=0.1;deltaz=0.1;depth=0.5;
% l=0.1;
alpha=cut.chipvelocityi/2/cut.thermaldiff;
% v/2D=61, [cos(fai)*l,sin(fai)l]=the segmental heat source position
% besselk close to zero when input is very large(>100,...)
q1=besselk(0, alpha.*((deltax-cos(cut.shearangle)*l).^2+(deltaz-sin(cut.shearangle)*l).^2+deltay.^2).^0.5);
q2=besselk(0, alpha.*((deltax-cos(cut.shearangle)*l).^2+(2*depth-deltaz-sin(cut.shearangle)*l).^2+deltay.^2).^0.5);

f1=@(l) (exp(-alpha.*(deltax-cos(cut.shearangle)*l))).*(q1+q2);
% range of shear heat source, depend on cutting depth
sl=depth/sin(cut.shearangle);
fp1=vpaintegral(f1,l,[0 sl]);
fp1r=vpa(fp1,6);

q3=besselk(0, alpha*((deltax+l).^2+(deltaz).^2+deltay.^2).^0.5 );
f2=@(l) (exp(-alpha*(deltax+l))).*q3;
% range of rubbing heat source,depend on tool flank wear
fp2=vpaintegral(f2,l,[0,0.08]);
fp2r=vpa(fp2,6);

beta=1/(2*pi*cut.thermalcond);
r=beta*fp1r+(1-cut.heatfracr)*beta*fp2r;

end