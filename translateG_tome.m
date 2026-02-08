function [GLog DiffLog]=translateG_tome(machineLog,machineset)
GLog={[0 0 0],0,0,"Initial Log"};
DiffLog={[0 0 0],0,0,"Initial Log"};
LogLine=length(machineLog(:,1));
for i=2:LogLine
    r=machineset.BtoTool;
    t=deg2rad(cell2mat(machineLog(i,2)));
    Ry = [cos(t) 0 sin(t); 0 1 0; -sin(t) 0 cos(t)];
    rotated_y=roty(rad2deg(t))*r';
    diff=r-rotated_y';
    position=transpose((cell2mat(machineLog(i,1))));
    position=[position(1)*2 position(2) position(3)];
    Bangle=cell2mat(machineLog(i,2));
    Cangle=cell2mat(machineLog(i,3));
    comment=string(machineLog(i,4));
    GLog=[GLog;{position,Bangle,Cangle,comment}];
    DiffLog=[DiffLog;{[diff(1) diff(2) diff(3)],Bangle,Cangle,comment}];
end


end