clc;

fv = stlread('cutter_tome.stl'); % Read STL data 
points=round(fv.Points,3); % 各点を三桁に丸める
points=unique(points,'rows'); % 丸めた結果重複したやつを削除する
plot3(points(:,1),points(:,2),points(:,3),'ob'); % この時点でのデータをプロットする

%% STLまんまだと取得点がすくないため、線形補完する
[theta,rho]=cart2pol(points(:,1),points(:,2)); % 円筒座標系に投射する
theta=round(theta,4); % 四桁に丸める
index=find(theta==0); %theta=0(つまりxz平面)  の部分を見つける。 
z=points(:,3);
[x,y]=pol2cart(theta(index),rho(index)); 
z=z(index);
plot3(x,y,z,'og');axis equal
% noindex=find(x~=49.2110);
% xm=[x(noindex); 49.700; 49.477; 49.250];ym=[y(noindex); 0; 0; 0];zm=[z(noindex); 33; 32.847; 32.614];
% lr_new=[xm ym zm];
lr_new=[x y z];
lr_new=sortrows(lr_new);
% xm=lr_new(:,1);ym=lr_new(:,2);zm=lr_new(:,3);
xm=lr_new(3:end-1,1);ym=lr_new(3:end-1,2);zm=lr_new(3:end-1,3);
% zm -17.7, -14, -> zm -23
tool.profileangleout=13.25;
tool.profileanglein=26.75;
tool.topline=-23;

deltaz=[tool.topline-zm(8),tool.topline-zm(end-1),tool.topline-zm(2)];
deltaxout=[deltaz(1)*tand(tool.profileanglein) deltaz(2)*tand(tool.profileangleout)];
deltaxin=[deltaz(1)*tand(tool.profileangleout) deltaz(3)*tand(tool.profileanglein)];

% half edge
lr_out=[50 0 -33;xm(9:end-1) ym(9:end-1) zm(9:end-1);xm(end-1)+deltaxout(2) 0 -23];
lr_in=[xm(2)-deltaxin(2) 0 -23;xm(2:8) ym(2:8) zm(2:8);50 0 -33];

% % total edge
% lr_out=[xm(8)-deltaxout(1) 0 -23; xm(8:end-1) ym(8:end-1) zm(8:end-1);xm(end-1)+deltaxout(2) 0 -23];
% lr_in=[xm(2)-deltaxin(2) 0 -23;xm(2:9) ym(2:9) zm(2:9);xm(9)+deltaxin(1) 0 -23];

plot3(lr_out(:,1),lr_out(:,2),lr_out(:,3),'ko');
hold on
plot3(lr_in(:,1),lr_in(:,2),lr_in(:,3),'ro');
hold off; axis equal

% control cutter mesh reso
pout=interparc(125,lr_out(:,1),lr_out(:,2),lr_out(:,3),'linear'); %線形補完する
pin=interparc(125,lr_in(:,1),lr_in(:,2),lr_in(:,3),'linear');
hold on;
plot3(pout(:,1),pout(:,2),pout(:,3),'-k'); 
plot3(pin(:,1),pin(:,2),pin(:,3),'-r');view([0,1,0]) 
hold off;
axis equal;axis tight

%% project on actual cutter plane
tool.rakeangle=deg2rad(-12);% based on the gleason cutter
tool.inclineanglep=deg2rad(20);tool.inclineanglem=deg2rad(-20);
n_targetp=rotz(rad2deg(tool.inclineanglep))*rotx(rad2deg(tool.rakeangle))*[0,1,0]';
n_targetm=rotz(rad2deg(tool.inclineanglem))*rotx(rad2deg(tool.rakeangle))*[0,1,0]';
n_targetnp=normr(n_targetp')';n_targetnm=normr(n_targetm')';
pout_act=project_cutter(pout,n_targetnm);
pin_act=project_cutter(pin,n_targetnp);


%% visualize the actual profile
% indx=find(p(:,1)>1);indx2=find(p_actualr(:,1)>1);
close all
figure("Name",'Actual cutter profile')
hold on
plot3(pout_act(:,1),pout_act(:,2),pout_act(:,3),'r-','linewidth',3.5);
plot3(pin_act(:,1),pin_act(:,2),pin_act(:,3),'r-','linewidth',3.5);
% hold off
axis equal;axis tight

% figure("Name",'Actual cutter profile2')
% hold on
% plot3(pout_actr(:,1),pout_actr(:,2),pout_actr(:,3),'r-','linewidth',3.5);
% plot3(pin_actr(:,1),pin_actr(:,2),pin_actr(:,3),'r-','linewidth',3.5);
% % hold off
% axis equal;axis tight
% view([1,0,0])
% atand((max(p_actualr(indx2,2))-min(p_actualr(indx2,2)))/...
%     (max(p_actualr(indx2,3))-min(p_actualr(indx2,3))));

%% projection method pproj=p−(p⋅n)n. n is the normalized target vector 
function p_actual=project_cutter(p,n_targetn)
% p_actual = zeros(size(p)); % allocate

% Let's define the top point (pivot) as one of these (for example, the first one).
pivot = [50,0,-33];  % [0, 0, 0] in this example

%% 2. Translate so pivot is at origin
% Subtract 'pivot' from every row
p_translated = p - pivot;  % pivot now goes to [0,0,0]

%% 3. Compute rotation matrix to align old normal with new normal
n_old = [0, 1, 0];            % Current plane normal
n_new = n_targetn;     % Desired plane normal

% Normalize the new normal
n_new = n_new / norm(n_new);

% Angle between n_old and n_new
theta = acos(dot(n_old, n_new)); 

% If the angle is very small, the vectors are almost aligned, 
% and you might not need to rotate. Otherwise, proceed:
if abs(theta) > 1e-12
    % Rotation axis (using the cross product)
    rotAxis = cross(n_old, n_new);
    rotAxis = rotAxis / norm(rotAxis);  % normalize the axis

    % Compute rotation matrix via Rodrigues' formula
    K = [           0, -rotAxis(3),  rotAxis(2);
           rotAxis(3),           0, -rotAxis(1);
          -rotAxis(2),  rotAxis(1),           0 ];

    % Rodrigues formula: R = I + (sin θ)K + (1 - cos θ)K^2
    I3 = eye(3);
    R = I3 + (sin(theta))*K + (1 - cos(theta))*(K*K);
else
    % The normals are already aligned, so just use identity
    R = eye(3);
end

%% 4. Rotate the translated points
p_rotated = (R * p_translated.')';  % result is N×3

%% 5. Translate back by adding the pivot
p_actual = p_rotated + pivot;


end
% view([cosd(30),sind(30),0])
% xlim([45,53])
% zlim([-34,-22])
% ylim([-2,0])
% [theta0,rho0]=cart2pol(pout_act(:,1),pout_act(:,2));
% [theta2,rho2]=cart2pol(pin_act(:,1),pin_act(:,2));