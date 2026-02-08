function str=GetPosition(Glog,name)
Position=cell2mat(Glog(find(string(Glog(:,4))==name),1));
Bangle=cell2mat(Glog(find(string(Glog(:,4))==name),2));
Cangle=cell2mat(Glog(find(string(Glog(:,4))==name),3));
for i=1:length(Position(:,1))
    str(i)="X"+num2str(Position(i,1))+"Y"+num2str(Position(i,2))+"Z"+num2str(Position(i,3));
end

end