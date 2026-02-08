function [ points ] =  cal_makechip_rotatetool(simu, points,disp,assemb,angle )
%% to calculate the cutting edge rotation of angle
dis=disp+simu.displace; %% depth of cut + distance between tool and work axis 
axis_rot=[1,0,0,0; 0,cos(assemb.incli_angle),-sin(assemb.incli_angle),0;...
    0,sin(assemb.incli_angle),cos(assemb.incli_angle),0;0,0,0,1];
axis_dis=[1 0 0 0; 0 1 0 0; 0 0 1 0; ...
    -dis*cos(assemb.offset_angle) -dis*sin(assemb.offset_angle) 0 1];
axis=[0,0,1,1];
new_axis=axis_rot*axis';
M = makehgtform('axisrotate',new_axis(1:3),-angle);

points=axis_dis'*points';


points=M*points;
axis_dis=[1 0 0 0; 0 1 0 0; 0 0 1 0; dis*cos(assemb.offset_angle) dis*sin(assemb.offset_angle) 0 1];
points=axis_dis'*points;
points=points';


end
