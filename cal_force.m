function [Ftc,Ffc,Frc,dAall]=cal_force(sb,sa,M)
%% B type of cutting forces, focus on cutting force, Habibi,et.al
% contact length
[D,~]=pdist2(sb,sa,'euclidean','smallest',1);
tu=D;
Nt=size(tu,2); % number of contact length
clc
size(tu)
%% cutting force coefficient
% input tu and M, output Kt,Hv
para_cutting_model;

M_ref=2.8;
Ktc_m=mean(Ktc,'omitnan')/M_ref*M;
Kfc_m=mean(Kfc,'omitnan')/M_ref*M;
Krc_m=mean(Krc,'omitnan')/M_ref*M;

% Ft, cutting force
% element of ds, edge
ds=nan(Nt-1,1);
for i=1:Nt-1
    deltas=sa(i+1)-sa(i);
    ds(i)=norm(deltas);
end
dt=tu(2:end)';
% tool-chip contact area
% size(ds)
% size(dt)
if size(ds,1)==size(dt,1)
    dA=(mean(cut.chipratio,'omitnan')*(1-tan(cut.efficientrakeangle))+sec(cut.efficientrakeangle)).*ds.*dt;
else
    dA=0;
end

% size(dA)
% size(Ktc_m)

% Ft, cutting force
dFtc=Ktc_m.*dA;
dAall=sum(dA);
Ftc=sum(dFtc);
% Ff, normal force, normal to work?
dFfc=Kfc_m.*dA;
Ffc=sum(dFfc);
% Fr, tangent force, tangent to cutting edge
dFrc=Krc_m.*dA;
Frc=sum(dFrc); % N
end