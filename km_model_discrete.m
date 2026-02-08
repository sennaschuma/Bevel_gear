%% moving heat source model based on discrete integral method
function [r]=km_model_discrete(x,y,z,xh,yh,zh,depth,cut,qs) % distance from heat source to target point (x,y,z) 
% qs, the shear heat flux, xyz, gear, xhyhzh, cutting edge
% l, the shear heat source length
l=0:0.001:depth/sin(cut.shearangle);
f1_sum=zeros(size(x));
deltax=x-xh;deltay=y-yh;deltaz=z-zh;
% deltax=0.1;deltay=0.1;deltaz=0.1;depth=0.5;
% l=0.1;
alpha=cut.chipvelocityi/2/cut.thermaldiff;
for i=1:length(l)
% alpha=v/2D, [cos(fai)*l,sin(fai)l]=the segmental heat source position
q1=besselk(0, alpha.*((deltax-cos(cut.shearangle)*l(i)).^2+(deltaz-sin(cut.shearangle)*l(i)).^2+deltay.^2).^0.5);
q2=besselk(0, alpha.*((deltax-cos(cut.shearangle)*l(i)).^2+(2*depth-deltaz-sin(cut.shearangle)*l(i)).^2+deltay.^2).^0.5);
if isnan(qs)
    continue
end
f1= qs/length(l).*(exp(-alpha.*(deltax-cos(cut.shearangle)*l(i)))).*(q1+q2);
f1_sum=f1_sum+f1;
end

% % rl, the rubbing heat source
% rl=0:0.008:0.08;
% f2_sum=zeros(size(x));
% for i=1:length(rl)
% q3=besselk(0, alpha*((deltax+rl(i)).^2+(deltaz).^2+deltay.^2).^0.5 );
% if isnan(qr)
%     continue
% end
% f2=(exp(-alpha*(deltax+rl(i)))).*q3;
% 
% f2_sum=f2_sum+f2;
% end

beta=1/(2*pi*cut.thermalcond);
% r=beta*f1_sum+(1-cut.heatfracr)*beta*f2_sum;
r=beta*f1_sum;

end