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
toolang_alpha=linspace(10,25,50);
toolang_beta=linspace(60,80,200);
[alpha,beta]=meshgrid(toolang_alpha,toolang_beta);
M_m1=zeros(length(toolang_alpha),length(toolang_beta));
M_m2=zeros(length(toolang_alpha),length(toolang_beta));
M_m3=zeros(length(toolang_alpha),length(toolang_beta));
for i=1:length(toolang_alpha)  
    for j=1:length(toolang_beta)
        Rf=rotationMatrix3D(theta,[0,1,0]');
        Rg1=rotationMatrix3D(toolang_alpha(i),[0,1,0]');
        Rg2=rotationMatrix3D(toolang_beta(j),[0,0,1]');
        % shear strain in shear band
        epsiloni=Rf'*Rg1'*Rg2'*es*Rg2*Rg1*Rf;
        epsilon=strainTensor(epsiloni);

        % apply Taylor model, using minimal work principle
        [Ma,~,~] = calcTaylor(inv(ori1)*epsilon,sS);% M is the taylor factor
        [Mb,~,~] = calcTaylor(inv(ori2)*epsilon,sS);% M is the taylor factor
        [Mc,~,~] = calcTaylor(inv(ori3)*epsilon,sS);% M is the taylor factor
        M_m1(i,j)=Ma;
        M_m2(i,j)=Mb;
        M_m3(i,j)=Mc;
    end
end


% M at different cutting direction
figure
hold on
% surf(alpha,beta,M_m1);
surf(alpha',beta',M_m2);
% surf(alpha,beta,M_m3);
shading interp
set(gca,'linewidth',1.5,'fontsize',14)
xlim([10 25])
ylim([60 80])
zlabel('M')
xlabel('\phi_t(degree)')
ylabel('\phi_i(degree)')
% legend('Cube','Goss','Rot-goss')
 
