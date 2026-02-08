function [SGA_leftx,SGA_bottom,SGA_rightx]=segment_gear(SGA)
% segement left,bottom,right gear surface
load ./compare/segment_lines20250325.mat
% format change
segment_line_left=cell2mat({segment_line_convex.Position}');
segment_line_mid=cell2mat({segment_line_root.Position}');
segment_line_right=cell2mat({segment_line_concave.Position}');
%線形補完
sl_left=interparc(1000,segment_line_left(1:end-1,1),segment_line_left(1:end-1,2),segment_line_left(1:end-1,3),'linear'); 
sl_bottom=interparc(1000,segment_line_mid(:,1),segment_line_mid(:,2),segment_line_mid(:,3),'linear'); 
sl_right=interparc(1000,segment_line_right(:,1),segment_line_right(:,2),segment_line_right(:,3),'linear'); 

% figure(4)
% plot3(sl_left(:,1),sl_left(:,2),sl_left(:,3),'r.');
% axis equal
% hold on
% plot3(sl_bottom(:,1),sl_bottom(:,2),sl_bottom(:,3),'r.');
% plot3(sl_right(:,1),sl_right(:,2),sl_right(:,3),'r.');
% plot3(SGA(:,1),SGA(:,2),SGA(:,3),'b.');
% hold off
SGA_left=zeros(length(SGA),3);
for j=1:length(sl_left)
    for i=1:length(SGA)
        if abs(sl_left(j,1)-SGA(i,1))<1e-1&&sl_left(j,2)-SGA(i,2)>0
            SGA_left(i,:)=SGA(i,1:3);
        end
    end
end
SGA_leftx=zeros(length(SGA_left),3);SGA_right=zeros(length(SGA_left),3);SGA_bottom=zeros(length(SGA_left),3);
for j=1:length(sl_bottom)
    for i=1:length(SGA_left)
        if abs(sl_bottom(j,1)-SGA_left(i,1))<1e-1&&sl_bottom(j,2)-SGA_left(i,2)<0
            SGA_leftx(i,:)=SGA_left(i,:);
        elseif abs(sl_bottom(j,1)-SGA_left(i,1))<1e-1&&abs(sl_bottom(j,2)-SGA_left(i,2))<1e-1
            SGA_bottom(i,:)=SGA_left(i,:);
        elseif abs(sl_bottom(j,1)-SGA_left(i,1))<1e-1&&sl_bottom(j,2)-SGA_left(i,2)>0
            SGA_right(i,:)=SGA_left(i,:);
        end
    end
end
SGA_rightx=zeros(length(SGA_right),3);
for j=1:length(sl_right)
    for i=1:length(SGA_right)
        if abs(sl_right(j,1)-SGA_right(i,1))<1e-1&&sl_right(j,2)-SGA_right(i,2)<0
            SGA_rightx(i,:)=SGA_left(i,:);
        end
    end
end
ind=find(SGA_leftx(:,1));ind2=find(SGA_rightx(:,1));ind3=find(SGA_bottom(:,1));
SGA_leftx=SGA_leftx(ind,:);SGA_rightx=SGA_rightx(ind2,:);SGA_bottom=SGA_bottom(ind3,:);

end