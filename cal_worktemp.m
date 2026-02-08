function [rall]=cal_worktemp(san,regear,tu,cut,qs)
%% workpiece shear heat
% rubbing heat
% workpiece combined

% s, the heat source, gear, the work surface
rall=zeros(size(regear.Z));
tic
for i=1:size(san,1) % the heat source num at current edge
    % temperature field by one point heat source
    cut.chipvelocityi=cut.chipvelocity(i,1);% cutting velocity, the first point
    % san, ucg points, tu, ucg thickness, qs, the first point 
    [r]=km_model_discrete(regear.X,regear.Y,regear.Z,san(i,1),san(i,2),san(i,3),tu(1,i),cut,qs(i,1));
    % r=km_model(rX,rY,rZ,san(i,1),san(i,2),san(i,3),tu(1,i),cut);
    rall=rall+r;% sum the temperature field
end
toc



% %% komanduri equation
% function r=km_model(x,y,z,xh,yh,zh,depth,cut) % distance from heat source to target point (x,y,z) 
% % l, the shear(rubbing) heat source length
% syms l;
% deltax=x-xh;deltay=y-yh;deltaz=z-zh;
% % deltax=0.1;deltay=0.1;deltaz=0.1;depth=0.5;
% % l=0.1;
% alpha=cut.chipvelocityi/2/cut.thermaldiff;
% % v/2D=61, [cos(fai)*l,sin(fai)l]=the segmental heat source position
% % besselk close to zero when input is very large(>100,...)
% % q1=besselk(0, alpha.*((deltax-0.79*l).^2+(deltaz-0.62*l).^2+deltay.^2).^0.5);
% % q2=besselk(0, alpha.*((deltax-0.79*l).^2+(2*depth-deltaz-0.62*l).^2+deltay.^2).^0.5);
% q1=bessela(alpha.*((deltax-cos(cut.shearangle)*l).^2+(deltaz-sin(cut.shearangle)*l).^2+deltay.^2).^0.5);
% q2=bessela(alpha.*((deltax-cos(cut.shearangle)*l).^2+(2*depth-deltaz-sin(cut.shearangle)*l).^2+deltay.^2).^0.5);
% f1=@(l) (exp(-alpha.*(deltax-cos(cut.shearangle)*l))).*(q1+q2);
% % range of shear heat source, depend on cutting depth
% sl=depth/sin(cut.shearangle);
% fp1=vpaintegral(f1,l,[0 sl]);
% 
% q3=besselk(0, alpha*((deltax+l).^2+(deltaz).^2+deltay.^2).^0.5 );
% f2=@(l) (exp(-alpha*(deltax+l))).*q3;
% % range of rubbing heat source,depend on tool flank wear
% fp2=vpaintegral(f2,l,[0,0.08]);
% 
% beta=1/(2*pi*cut.thermalcond);
% r=beta*fp1+(1-cut.heatfracr)*beta*fp2;
% r=double(r);
% end
% 
% % approximation of bessel function to save time
% function q=bessela(M)
% x_small_cutoff=0.2;
% x_large_cutoff=5;
% q=zeros(size(M));
% for i=1:length(M)
%     if M(i)<x_small_cutoff
%         q(i)=-log(M(i)/2)-0.57721+M(i).^2/4-M(i)^4/64;
%     elseif M(i)>x_large_cutoff
%         q(i)=sqrt(pi/2*M(i).^-1)*exp(1+1/8./M(i)+9/128*M(i).^-2);
%     else
%         q(i)=-log(M(i)/2)-0.57721+M(i).^2/4-M(i)^4/64;
%     end
% end
% 
% end
% end