function [X,Y,Z]=extract_real_machined_shape250611(fv)
clc;

points=round(fv.Points,3); % 3桁に丸める
points=unique(points,'rows');% 重複を削除
figure(1)
plot3(points(:,1),points(:,2),points(:,3),'.b');
axis equal
% return to right position
figure(2)
% load circle3points250611-con.mat
load circle3points250611.mat


% out_circlei=cell2mat({out_ring_con.Position}');
out_circlei=cell2mat({outer_ring.Position}');


p1=out_circlei(1,:);p2=out_circlei(2,:);p3=out_circlei(3,:);

[centerp,radp,v1p,v2p] = circlefit3d(p1,p2,p3);
% [centerq,radq,v1q,v2q] = circlefit3d(q1,q2,q3);

hold on
% axs=line([centerp(:,1),centerq(:,1)],[centerp(:,2),centerq(:,2)],[centerp(:,3),centerq(:,3)]);


plot3(points(:,1),points(:,2),points(:,3),'k.');
plot3(p1(:,1),p1(:,2),p1(:,3),'bo');hold on;plot3(p2(:,1),p2(:,2),p2(:,3),'bo');plot3(p3(:,1),p3(:,2),p3(:,3),'bo');plot3(centerp(1),centerp(2),centerp(3),"ro")
% plot3(q1(:,1),q1(:,2),q1(:,3),'bo');hold on;plot3(q2(:,1),q2(:,2),q2(:,3),'bo');plot3(q3(:,1),q3(:,2),q3(:,3),'bo');
view(3)

for i=1:361,
    ti = i/180*pi;
    xp = centerp(:,1)+sin(ti)*radp.*v1p(:,1)+cos(ti)*radp.*v2p(:,1);
    yp = centerp(:,2)+sin(ti)*radp.*v1p(:,2)+cos(ti)*radp.*v2p(:,2);
    zp = centerp(:,3)+sin(ti)*radp.*v1p(:,3)+cos(ti)*radp.*v2p(:,3);
    plot3(xp,yp,zp,'r.');
    
%     xq = centerq(:,1)+sin(ti)*radq.*v1q(:,1)+cos(ti)*radq.*v2q(:,1);
%     yq = centerq(:,2)+sin(ti)*radq.*v1q(:,2)+cos(ti)*radq.*v2q(:,2);
%     zq = centerq(:,3)+sin(ti)*radq.*v1q(:,3)+cos(ti)*radq.*v2q(:,3);
%     plot3(xq,yq,zq,'k.');
end

xlabel('x')
ylabel('y')
zlabel('z')
axis equal;grid on;rotate3d on;hold off;


% vector perpendicular to surface
vect=cross(v1p,v2p);
% z_axis=[0 0 1];
z_axis=[0 0 -1];
%% rotate to another vector
% Determine the angle between the vector and the z-axis
theta = acos(dot(vect, z_axis)/(norm(vect)*norm(z_axis)));
% Determine the axis of rotation
axisr = cross(vect, z_axis)/norm(cross(vect, z_axis));
% Construct the rotation matrix using Rodrigues' formula
K = [0 -axisr(3) axisr(2); axisr(3) 0 -axisr(1); -axisr(2) axisr(1) 0];
R = eye(3) + sin(theta)*K + (1-cos(theta))*K*K;
% Apply the rotation matrix to the vector
gear_rot= (R*([points(:,1),points(:,2),points(:,3)]'))';
centerpnew=(R*([centerp(:,1),centerp(:,2),centerp(:,3)]'))';

M1 = makehgtform('translate',[-centerpnew(1) -centerpnew(2) 0]);
gear_rot=(M1*[gear_rot, ones(size(gear_rot,1),1)]')';

% translate to zero position
gear_rot(:,3)=gear_rot(:,3)-max(max(gear_rot(:,3)));
% only the tooth
index0=find(gear_rot(:,3)>-20);%index of the z value larger than 20
gear_rot=gear_rot(index0,:);
figure(3)
plot3(gear_rot(:,1),gear_rot(:,2),gear_rot(:,3),"b.")
hold on
plot3(centerpnew(1),centerpnew(2),centerpnew(3),"ro");hold off
axis equal;grid on;view([1,1,1])




%位相調整
% M2 = makehgtform('zrotate',0.035*pi);
M2 = makehgtform('zrotate',(3.2)/180*pi);% con-steel
M2 = makehgtform('zrotate',(3.2-6.4+18)/180*pi);
% M2 = makehgtform('zrotate',0.0565*pi);
% M2 = makehgtform('zrotate',0.0460*pi);
% M2 = makehgtform('zrotate',0.00*pi);
gear_rot=(M2*[gear_rot]')';

mr_shape=double(gear_rot);
[theta,rho]=cart2pol(mr_shape(:,1),mr_shape(:,2)); %円筒座標系に投影する


%円弧
index=find(-pi/10<theta&theta<pi/10);
Theta=theta(index);Rho=rho(index);Z=mr_shape(:,3);Z=Z(index);

% [Theta,Rho]=meshgrid(Theta,Rho);
% 
% Z=griddata(theta,rho,mr_shape(:,3),Theta,Rho);

% Z=Z-max(max(Z))+0.5;

% mrgear.x=X;mrgear.y=Y;mrgear.z=Z;
X=gear_rot(:,1);Y=gear_rot(:,2);Z=gear_rot(:,3);


end