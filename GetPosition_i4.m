function str=GetPosition_i4(Glog,m)
Position=cell2mat(Glog(m,1));
Bangle=cell2mat(Glog(m,2));
Cangle=cell2mat(Glog(m,3));
for i=1:length(Position(:,1))
%     str(i)="X"+num2str(Position(i,1))+"Y"+num2str(Position(i,2))+"Z"+num2str(Position(i,3))+...
%         "B"+num2str(Bangle(i,1))+"C=IC("+num2str(-Cangle(i,1))+")";
    str(i)="X"+num2str(Position(i,1))+"Y"+num2str(Position(i,2))+"Z"+num2str(Position(i,3))+"H"+num2str(Cangle(i,1));
end

end