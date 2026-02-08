%% ギリギリ当たらないZを探すプログラム
load("FindZ_counter.mat");

%最初の一回
gearzmin=min(min(gear.Z));
cutter_center(3)=cutter_center(3)+counter_z*sin(machineset.machinerootangle);
cutter_center(1)=cutter_center(1)-counter_z*cos(machineset.machinerootangle);
cutter.Z=cutter.Z+counter_z*sin(machineset.machinerootangle);
cutter.X=cutter.X-counter_z*cos(machineset.machinerootangle);

% revser for check
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,-1*rad2deg(machineset.machinerootangle));
[gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,-1*rad2deg(machineset.machinerootangle));

% check from the x axis
Xi=griddata(reshape(cutter.Y,[],1),reshape(cutter.Z,[],1),reshape(cutter.X,[],1),...
            gear.Y,gear.Z);
index=find(gear.X>Xi);
% revser back
[cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.machinerootangle));
[gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,rad2deg(machineset.machinerootangle));
% 
% if the cutter is above gear
if isempty(index)
        while true
        cutter_center(3)=cutter_center(3)+sin(machineset.machinerootangle)*res_z;
        cutter_center(1)=cutter_center(1)-cos(machineset.machinerootangle)*res_z;
        cutter.Z=cutter.Z+sin(machineset.machinerootangle)*res_z;
        cutter.X=cutter.X-cos(machineset.machinerootangle)*res_z;
        gearzmin=min(min(gear.Z));
        % revser for check
        [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,-1*rad2deg(machineset.machinerootangle));
        [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,-1*rad2deg(machineset.machinerootangle));
        
        % check from the x axis
        Xi=griddata(reshape(cutter.Y,[],1),reshape(cutter.Z,[],1),reshape(cutter.X,[],1),...
                    gear.Y,gear.Z);
        index=find(gear.X>Xi);
        % revser back
        [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.machinerootangle));
        [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,rad2deg(machineset.machinerootangle));
        % 
        gear.Z(gear.Z<gearzmin)=NaN;        
        
        if ~isempty(index)
            break
        else
            counter_z=counter_z+res_z;
        end
        end
else
     while true
        gearzmin=min(min(gear.Z));
        % revser for check
        [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,-1*rad2deg(machineset.machinerootangle));
        [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,-1*rad2deg(machineset.machinerootangle));
        
        % check from the x axis
        Xi=griddata(reshape(cutter.Y,[],1),reshape(cutter.Z,[],1),reshape(cutter.X,[],1),...
                    gear.Y,gear.Z);
        index=find(gear.X>Xi);
        % revser back
        [cutter.X,cutter.Y,cutter.Z]=mroty(cutter.X,cutter.Y,cutter.Z,rad2deg(machineset.machinerootangle));
        [gear.X,gear.Y,gear.Z]=mroty(gear.X,gear.Y,gear.Z,rad2deg(machineset.machinerootangle));
        % 
        gear.Z(gear.Z<gearzmin)=NaN;        
        if isempty(index)
            break
        else
            counter_z=counter_z-res_z;
        end
        cutter_center(3)=cutter_center(3)-sin(machineset.machinerootangle)*res_z;
        cutter_center(1)=cutter_center(1)+cos(machineset.machinerootangle)*res_z;
        cutter.Z=cutter.Z-sin(machineset.machinerootangle)*res_z;
        cutter.X=cutter.X+cos(machineset.machinerootangle)*res_z;
     end
end
save FindZ_counter counter_z
% cutter_center(3)=cutter_center(3)-counter_z*sin(machineset.machinerootangle);
% cutter_center(1)=cutter_center(1)+counter_z*cos(machineset.machinerootangle);
% cutter.Z=cutter.Z-counter_z*sin(machineset.machinerootangle);
% cutter.X=cutter.X+counter_z*cos(machineset.machinerootangle);