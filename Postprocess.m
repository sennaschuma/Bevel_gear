clc;
clear;
close all;
%% component of the Gcode are: 0) mode setting; 1) machine setting; 2) Intial positioning
% 3) formate cut (plunging cut); 4) generating cut on convex flank; 5)
% generating cut on concave flank; 6) retract motion; 7) teeth number check
% and iteration
Gcode=[];

%% 0) mode setting;
number="0531";
Gcode=ProgramNo(Gcode,number);
Gcode=MODEset(Gcode);

%% 1) machine setting
Setparameters;

% set memory marco variables
sharp500.value=machineset.cradleangle;sharp500.sign='#500';
sharp501.value=machineset.tiltangle;sharp501.sign='#501';
sharp502.value=machineset.swivelangle;sharp502.sign='#502';
sharp503.value=machineset.rootangl;sharp503.sign='#503';
sharp504.value=machineset.radialdistance;sharp504.sign='#504';
sharp505.value=machineset.workoffset;sharp505.sign='#505';
sharp506.value=machineset.slidingbase;sharp506.sign='#506';
sharp507.value=machineset.machinecentercrosspoint;sharp507.sign='#507';

%% 2) Intial positioning
O5001_Intialpositioning

%% 3) formate cut (plunging cut)
O5002_formatecut;
%finish it
%x,y,z,
% set the second point
% depth of cut
% height of tooth
% 1 
% only two point
% 歯車の円弧形状

%% 4) generating cut on convex flank; 
O5003_generatingcutconvex;

%% 5) generating cut on concave flank;
O5004_generatingcutconcave;


%% 6) retract motion



%% output Gcode
GcodeTest = fopen('./GcodeTest.txt','w');
for i=1:length(Gcode)
    fprintf(GcodeTest,append(Gcode(i),"\n"));
end
fclose(GcodeTest);



%% functions
function Gcode=ProgramNo(Gcode,number)
progno=append('O',number);
Gcode=[Gcode;progno];
end

function Gcode=MODEset(Gcode)
mode=append("G49", "G43.1", "G00");

Gcode=[Gcode;mode];

end

function Gcode=Addcomment(Gcode,comment)
Gcode=[Gcode;comment];
end

function Gcode=Addsharpposition(Gcode,command, axisnum,sharp)
Gcode=[Gcode;append(command, axisnum,sharp.sign)];
end

function Gcode=AddG01position(Gcode,p,F)
Gcode=[Gcode;append("G01", "X",num2str(p(1),'%.3f'),"Y",num2str(p(2),'%.3f'),"Z",num2str(p(3),'%.3f'),...
       "B",num2str(p(4),'%.3f'),"C",num2str(p(5),'%.3f'),'F',num2str(F))];
end


function point=formatecut(gear)
% this returns the final position of the cutter the based on the gear
% parameter for formate cut
point=[1,2,3,4,5];
end




