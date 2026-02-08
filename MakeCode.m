%% This code makes Gcode based on MachineLog
% Run this code after Runme.m
MachineLog=[MachineLog(:,1),MachineLog(:,2),MachineLog(:,3),MachineLog(:,4)];
%% Convert Machine log
[Glog DiffLog]=translateG(MachineLog,machineset);

%% O5000
O5000=Gcode;
O5000=O5000.Makecode("O5000_VERICUT");

% set params
O5000=O5000.AddComment("(Set Parameters)");
O5000=O5000.setparam_int(100,gear.toothnumber);

% set tool
O5000=O5000.Toolset(3);

% Call subprograms
O5000=O5000.AddComment("(Initial Positioning)");
O5000=O5000.Callsubcode(5001,1);%O5001
O5000=O5000.AddComment("(Formete Cut)");
O5000=O5000.Callsubcode(5002,"#100");%O5002

O5000=O5000.AddComment("(Generating Cut Convex)");
O5000=O5000.Callsubcode(5003,"#100");%O5003
O5000=O5000.AddComment("(Generating Cut Concave)");
O5000=O5000.Callsubcode(5004,"#100");%O5004

% Retract 
Position=GetPosition(Glog,"Initial and final position");
O5000=O5000.G0("",Position);
Offset=GetOffset(DiffLog,"Initial and final position");
O5000=O5000.Local_Offset(Offset,"off");
O5000=O5000.G0("","X200B0");

% Write Gcode
WriteG(O5000,"O5000","nc");


%% O5001
O5001=Gcode;
%O5001=O5001.Makecode("O5001");
O5001=O5001.Makesubcode(5001);

% G54
O5001=O5001.AddComment("G54");

% Local Offset and Initial Positioning
O5001=O5001.AddComment("G0B-37.76");
Offset=GetOffset(DiffLog,"Initial and final position");
O5001=O5001.Local_Offset(Offset,"on");
Position=GetPosition(Glog,"Initial and final position");
O5001=O5001.G0("G90",Position);

% Position 1
Position=GetPosition(Glog,"Position 1_XY");
O5001=O5001.G01("G90",Position);
Position=GetPosition(Glog,"Position 1_Retract");
O5001=O5001.G01("G90",Position);

% Spindle on
O5001=O5001.Spindle(2000,"on");

% Subprogram End
O5001=O5001.Endsub;

% Write Gcode
WriteG(O5001,"O5001","nc");


%% O5002
O5002=Gcode;
%O5002=O5002.Makecode("O5002");
O5002=O5002.Makesubcode(5002);

%set param
O5002=O5002.setparam_int(1,360/gear.toothnumber);

%Plunging in/out
Position=GetPosition(Glog,"Position 1");
O5002=O5002.G01("G90",Position);
Position=GetPosition(Glog,"Plunging_In");
O5002=O5002.G01("G90",Position);
Position=GetPosition(Glog,"Plunging_out");
O5002=O5002.G01("G90",Position);
Position=GetPosition(Glog,"Position 1_Retract");
O5002=O5002.G01("G90",Position);

%Rotate work/next tooth
O5002=O5002.AddComment("G91C#1");
O5002=O5002.AddComment("G90");

% Subprogram End
O5002=O5002.Endsub;

% Write Gcode
WriteG(O5002,"O5002","nc");

% %% O5003
% O5003=Gcode;
% O5003=O5003.Makesubcode(5003);
% sum1=0;
% %set param
% O5003=O5003.setparam_int(1,360/gear.toothnumber);
% 
% %Plunging in
% Position=GetPosition(Glog,"Plunging_In");
% O5003=O5003.G01("G90",Position);
% 
% %Rolling
% index=find(string(Glog(:,4))=="Convex Rolling1");
% for i=index(1):index(end)
%     Position=GetPosition_i(Glog,i);
%     O5003=O5003.G01("G90",Position);
%     Cangle=GetPosition_i2(Glog,i);
%     O5003=O5003.G0("G91",Cangle);
% 
% end
% % index2=find(string(Glog(:,4))=="Convex Rolling2");
% % for i=index2(1):index2(end)
% %     Position=GetPosition_i(Glog,i);
% %     O5003=O5003.G01("G90",Position);
% % %     Cangle=GetPosition_i2(Glog,i);
% % %     O5003=O5003.G0("G91",Cangle);
% %     
% % end
% %Plunging_Out
% 
% % retract to safe position
% O5003=O5003.AddComment("G91G01X10.Z10.");
% 
% %rot gear back
% index=find(string(Glog(:,4))=="Convex Rolling1");
% su="C"+num2str(-sum(cell2mat(Glog(index(1):index(end),3))));
% O5003=O5003.G0("G91",su);
% 
% %Retract
% Position=GetPosition(Glog,"Position 1_Retract");
% O5003=O5003.G01("G90",Position);
% 
% %Rotate work/next tooth
% O5003=O5003.AddComment("G91C#1");
% O5003=O5003.AddComment("G90");
% 
% % Subprogram End
% O5003=O5003.Endsub;
% % Write Gcode
% WriteG(O5003,"O5003","nc");

%% O5004
O5004=Gcode;
O5004=O5004.Makesubcode(5004);
sum2=0;
%set param
O5004=O5004.setparam_int(1,360/gear.toothnumber);

%Plunging in
Position=GetPosition(Glog,"Plunging_In");
O5004=O5004.G01("G90",Position);

%Rolling(simu)
index=find(string(Glog(:,4))=="Concave Rolling1");
for j=1:20
    for i=index(1):index(end)
        Position=GetPosition_i(Glog,i,j);
        O5004=O5004.G01("G90",Position);
    end
    O5004=O5004.AddComment("G91G01X10.Z10.");
    
%     %rot gear back
%     index=find(string(Glog(:,4))=="Concave Rolling1");
%     % su="C"+num2str(-sum(cell2mat(Glog(index(1):index(end),3))));
%     % su="C"+num2str(sum(-cell2mat(Glog(index(1):index(end),3))));
%     su="C"+num2str(-cell2mat(Glog(index(end),3)));
%     O5004=O5004.G0("G90",su);
    O5004=O5004.AddComment("G91C64");
    %Rotate work/next tooth
    O5004=O5004.AddComment("G91C#1");
    %Retract
    Position=GetPosition(Glog,"Plunging_out");
    O5004=O5004.G01("G90",Position);
    %in
    Position=GetPosition(Glog,"Plunging_In");
    O5004=O5004.G01("G90",Position);
    
    


end

%     Cangle=GetPosition_i2(Glog,i);
%     O5004=O5004.G0("G91",Cangle);
    
% %Roll(no-simu)
% index=find(string(Glog(:,4))=="Concave Rolling1");
% for i=index(1):index(end)
%     Position=GetPosition_i5(Glog,i);
%     O5004=O5004.G01("G90",Position);
%     Cangle=GetPosition_i2(Glog,i);
%     O5004=O5004.G0("G91",Cangle);
%     
% end

% % no-simu(simu delete)
% 
% % retract to safe position
% O5004=O5004.AddComment("G91G01X10.Z10.");
% 
% %rot gear back
% index=find(string(Glog(:,4))=="Concave Rolling1");
% % su="C"+num2str(-sum(cell2mat(Glog(index(1):index(end),3))));
% su="C"+num2str(sum(-cell2mat(Glog(index(1):index(end),3))));
% O5004=O5004.G0("G91",su);

%Retract
Position=GetPosition(Glog,"Position 1_Retract");
O5004=O5004.G01("G90",Position);

% % no-simu(simu delete)
% O5004=O5004.AddComment("G91C#1");
% O5004=O5004.AddComment("G90");

% Subprogram End
O5004=O5004.Endsub;
% Write Gcode
WriteG(O5004,"O5004","nc");



