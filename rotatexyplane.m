%% rotate to normal to xy plane for remesh
function SGA=rotatexyplane(SGA,theta1,theta2)
% rotate the ground before mesh
% rotate spiral angle
M4 = makehgtform('zrotate',theta1);
%rotate machined gear
SGA=(M4*[SGA(:,1),SGA(:,2),SGA(:,3),ones(size(SGA,1),1)]')';
% rotate 90 angle
M5 = makehgtform('xrotate',theta2*pi);
SGA=(M5*[SGA(:,1),SGA(:,2),SGA(:,3),ones(size(SGA,1),1)]')';
SGA=SGA(:,1:3);
end