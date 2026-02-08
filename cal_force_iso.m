function [Ftc,Ffc,Frc,dAall,dt,ds,Kt]=cal_force_iso(sb,sa)
%% B type of cutting forces, focus on cutting force, Habibi,et.al
% contact length
[D,~]=pdist2(sb,sa,'euclidean','smallest',1);
tu=D;
Nt=size(tu,2); % number of contact length
tol=2.2e-1; % average ds approximate equal to 0.213

%% cutting force coefficient
para_cutting_model_iso;

% M_ref=2.8;
% Ktc_m=Ktc/M_ref*M;
% Kfc_m=Kfc/M_ref*M;
% Krc_m=Krc/M_ref*M;

% sorted=sort(s(:),'descend');
% sorted(1)

% Ft, cutting force
% element of ds, edge
ds=nan(Nt-1,1);
for i=1:Nt-1
    deltas=sa(i+1)-sa(i);
    ds(i)=norm(deltas);
    % remove incontinuous at some point
    if ds(i)>tol
        ds(i)=0;
    end
end
dt=tu(2:end)';
% tool-chip contact area
% size(ds)
% size(dt)
if size(ds,1)==size(dt,1)
    dA=(cut.chipratio*(1-tan(cut.efficientrakeangle))+sec(cut.efficientrakeangle)).*ds.*dt;
else
    dA=0;
end

% Ft, cutting force
dFtc=Ktc.*dA;
dAall=sum(dA);
Ftc=sum(dFtc);
% Ff, normal force, normal to work?
dFfc=Kfc.*dA;
Ffc=sum(dFfc);
% Fr, tangent force, tangent to cutting edge
dFrc=Krc.*dA;
Frc=sum(dFrc); % N

Kt=[Ktc Kfc Krc];

end