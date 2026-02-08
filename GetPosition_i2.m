function str=GetPosition_i2(Glog,m)
    Cangle=cell2mat(Glog(m,3));
    for i=1:length(Cangle(:,1))
        str(i)="C"+num2str(Cangle(i,1));
    end

end