function str=GetPosition_i(Glog,m,j)
Position=cell2mat(Glog(m,1));
Bangle=cell2mat(Glog(m,2));
Cangle=cell2mat(Glog(m,3));
for i=1:length(Position(:,1))
% j=round(m/length(Position(:,1)));% integer
str(i)="X"+num2str(Position(i,1))+"Y"+num2str(Position(i,2))+"Z"+num2str(Position(i,3))+...
    "B"+num2str(Bangle(i,1))+"C"+num2str(Cangle(i,1)+(j-1)*18);
end

end