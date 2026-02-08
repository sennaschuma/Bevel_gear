function M_m2=Taylor_model_gearcut(toolang_alpha,toolang_beta)
%% crystal symmetrise
CS=crystalSymmetry('m-3m', ...
    [2.86 2.86 2.86], ...      % lattice parameters a,b,c (Å) for bcc
    'mineral', 'Fe-bcc', ...   % optional name
    'color', 'light blue');
%% create crystal orientation
% cube, 90 scan
ori1=orientation.byEuler(0*degree,0*degree,0*degree,CS);
% goss, 67 scan
ori2=orientation.byEuler(0*degree,45*degree,0*degree,CS);
% rotate goss, 0 scan
ori3=orientation.byEuler(90*degree,45*degree,0*degree,CS);

% gpuarray

%% input of shear strain in sample coordinate
% ou =0.2;
ou=2;
es=ou/2*[0 1 0;0 1 0;0 0 0];

% consider bcc slip systems
ss=slipSystem.bcc(CS);

% Suppose we have an array of CRSS values, one for each slipSystem.
% 1x 12 slip systems
myCRSS = [150, 150, 200];  % length must match numel(ss)

% You can store it in the 'UserData' field (or something similar) if you wish:
for i = 1:3
    ss(i).CRSS = myCRSS(i);
end

sS = symmetrise(ss);
% shear angle
theta=deg2rad(24);
% tool angle (alpha,beta)

M_m1=zeros(length(toolang_alpha),1);
M_m2=zeros(length(toolang_alpha),1);
M_m3=zeros(length(toolang_alpha),1);

for i=1:length(toolang_alpha)      
        Rf=rotationMatrix3D(theta,[0,1,0]');
        Rg1=rotationMatrix3D(toolang_alpha(i),[0,1,0]');
        Rg2=rotationMatrix3D(toolang_beta(i),[0,0,1]');
        % shear strain in shear band
        epsiloni=Rf'*Rg1'*Rg2'*es*Rg2*Rg1*Rf;
        epsilon=strainTensor(epsiloni);

        % apply Taylor model, using minimal work principle
        [Ma,~,~] = calcTaylor(inv(ori1)*epsilon,sS);% M is the taylor factor
        [Mb,~,~] = calcTaylor(inv(ori2)*epsilon,sS);% M is the taylor factor
        [Mc,~,~] = calcTaylor(inv(ori3)*epsilon,sS);% M is the taylor factor
        M_m1(i)=Ma*0.65+2.2*0.35;
        M_m2(i)=Mb*0.15+2.2*0.85;
        M_m3(i)=Mc*0.62+2.2*0.38;    
end


end





