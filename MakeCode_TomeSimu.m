%% This code makes Gcode based on MachineLog
% Run this code after Runme.m
MachineLog=[MachineLog(:,1),MachineLog(:,2),MachineLog(:,3),MachineLog(:,4)];
%% Convert Machine log
[Glog DiffLog]=translateG_tome(MachineLog,machineset);

%% O5000
O5000=Gcode;
O5000=O5000.Makecode("O5000");

% origin return
O5000=O5000.OrizinReturn("U","V");
O5000=O5000.OrizinReturn("W","None");

% set params
O5000=O5000.AddComment("(Set Parameters)");
O5000=O5000.setparam_int(100,gear.toothnumber);

% set work cordinate
O5000=O5000.setCordinate(54);
O5000=O5000.OrizinReturn("U","V");

% cancel params
O5000=O5000.cancelParams();

% set tool
O5000=O5000.ATCcycle("001","001",4);

% Call subprograms
O5000=O5000.AddComment("(Initial Positioning)");
O5000=O5000.Callsubcode(5001,1);%O5001
O5000=O5000.AddComment("(Formete Cut)");
O5000=O5000.AddComment("M01");
O5000=O5000.Callsubcode(5002,"#100");%O5002
O5000=O5000.AddComment("(Generating Cut Convex)");
O5000=O5000.AddComment("M01");
% O5000=O5000.Callsubcode(5003,"#100");%O5003
% O5000=O5000.AddComment("(Generating Cut Concave)");
% O5000=O5000.AddComment("M01");
O5000=O5000.Callsubcode(5004,"#100");%O5004

% Retract 
O5000=O5000.G0("","X200.Z100.Y0M90");

% Origin Return
O5000=O5000.OrizinReturn("U","V");
O5000=O5000.OrizinReturn("W","B");

% End Code
O5000=O5000.EndCode();

% Write Gcode
WriteG(O5000,"O5000","nc");


%% O5001
O5001=Gcode;
%O5001=O5001.Makecode("O5001");
O5001=O5001.Makesubcode(5001);

% Initialize C-axis
O5001=O5001.AddComment("M91");
O5001=O5001.AddComment("G28H0");
O5001=O5001.AddComment("G50C0");

% G54
O5001=O5001.AddComment("G54");
O5001=O5001.AddComment("G00G40G97G99T001001M90");

% Local Offset and Initial Positioning
% O5001=O5001.OffsetConv(-37.76);
O5001=O5001.OffsetConv(-37.01);

%% 
Position=GetPosition(Glog,"Initial and final position");
O5001=O5001.G0("",Position);

% Position 1
O5001=O5001.AddComment("M408");
% Position=GetPosition(Glog,"Position 1_XY");
% O5001=O5001.G01_FPM(Position,100);
% Position=GetPosition(Glog,"Position 1_Retract");
% O5001=O5001.G01("",Position);
O5001=O5001.AddComment("M409");
%%

% Spindle on
O5001=O5001.AddComment("G97S2000M88");

% Subprogram End
O5001=O5001.Endsub;

% Write Gcode
WriteG(O5001,"O5001","nc");


%% O5002
O5002=Gcode;
%O5002=O5002.Makecode("O5002(FORMATE CUT)");
O5002=O5002.Makesubcode(5002);

%set param
O5002=O5002.setparam_int(1,360/gear.toothnumber);

%Lock Spindle
O5002=O5002.Lock_Spindle("Lock");

%Plunging in/out
Position=GetPosition(Glog,"Position 1");
O5002=O5002.G01_FPR(Position,0.05);
Position=GetPosition(Glog,"Plunging_In");
O5002=O5002.G01("",Position);
Position=GetPosition(Glog,"Plunging_out");
O5002=O5002.G01("",Position);
Position=GetPosition(Glog,"Position 1_Retract");
O5002=O5002.G01("",Position);

%Unlock Spindle
O5002=O5002.Lock_Spindle("Unlock");

%Rotate work/next tooth
O5002=O5002.AddComment("G00H#1");

% Subprogram End
O5002=O5002.Endsub;

% Write Gcode
WriteG(O5002,"O5002","nc");

%% 05003
O5003=Gcode;
O5003=O5003.Makesubcode(5003);

%set param
O5003=O5003.setparam_int(1,360/gear.toothnumber);

%Plunging in
Position=GetPosition(Glog,"Position 1");
% O5003=O5003.G01("",Position+"B-37.76");
O5003=O5003.G01("",Position);
Position=GetPosition(Glog,"Plunging_In");
O5003=O5003.G01("",Position);

%Rolling
index=find(string(Glog(:,4))=="Convex Rolling1");
for i=index(1):index(end)
    Position=GetPosition_i4(Glog,i);
    O5003=O5003.G01("",Position);
%     Cangle=GetPosition_i3(Glog,i);
%     O5003=O5003.G0("",Cangle);

end
% index=find(string(Glog(:,4))=="Convex Rolling2");
% for i=index(1):index(end)
%     Position=GetPosition_i(Glog,i);
%     O5003=O5003.G01("G90",Position);
% end
%Plunging_Out

% retract to safe position
O5003=O5003.AddComment("G01U10.W10.");

%rot gear back
index=find(string(Glog(:,4))=="Convex Rolling1");
su="H"+num2str(-sum(cell2mat(Glog(index(1):index(end),3))));
O5003=O5003.G0("",su);

%Retract
Position=GetPosition(Glog,"Position 1_Retract");
O5003=O5003.G01("",Position);

%Rotate work/next tooth
O5003=O5003.AddComment("H#1");
% O5003=O5003.AddComment("XZW");

% Subprogram End
O5003=O5003.Endsub;
% Write Gcode
WriteG(O5003,"O5003","nc");

%% O5004
O5004=Gcode;
O5004=O5004.Makesubcode(5004);

%set param
O5004=O5004.setparam_int(1,360/gear.toothnumber);

%Plunging in
Position=GetPosition(Glog,"Position 1");
% O5004=O5004.G01("",Position+"B-37.76");
O5004=O5004.G01("",Position);
Position=GetPosition(Glog,"Plunging_In");
O5004=O5004.G01("",Position);

%Rolling
index=find(string(Glog(:,4))=="Concave Rolling1");
for i=index(1):index(end)
    Position=GetPosition_i4(Glog,i);
    O5004=O5004.G01("",Position);
%     Cangle=GetPosition_i3(Glog,i);
%     O5004=O5004.G0("",Cangle);
    
end
% index=find(string(Glog(:,4))=="Concave Rolling2");
% for i=index(1):index(end)
%     Position=GetPosition_i(Glog,i);
%     O5004=O5004.G01("G90",Position);
% end

% retract to safe position
O5004=O5004.AddComment("G01U10.W10.");

%rot gear back
index=find(string(Glog(:,4))=="Concave Rolling1");
su="H"+num2str(-sum(cell2mat(Glog(index(1):index(end),3))));
O5004=O5004.G0("",su);

%Retract
Position=GetPosition(Glog,"Position 1_Retract");
O5004=O5004.G01("",Position);

%Rotate work/next tooth
O5004=O5004.AddComment("H#1");
% O5004=O5004.AddComment("XZW");

% Subprogram End
O5004=O5004.Endsub;
% Write Gcode
WriteG(O5004,"O5004","nc");


