classdef Gcode
    properties
        Code
    end
    methods
        % constructer 
        function obj=Makecode(obj,Filename)
                obj.Code=["%";Filename+"(MAIN PROGRAM)"];
        end

        % Make sub program
        function obj=Makesubcode(obj,Name)
            code_add="%";
            obj.Code=cat(1,obj.Code,code_add);
            code_add="O"+num2str(Name);
            obj.Code=cat(1,obj.Code,code_add);
        end

        %Call subprogram
        function obj=Callsubcode(obj,codenum,callnum)
            if ischar(callnum)==1
                code_add="M98"+"P"+num2str(codenum)+"L"+callnum;
            else
                code_add="M98"+"P"+num2str(codenum)+"L"+num2str(callnum);
            end
            obj.Code=cat(1,obj.Code,code_add);
        end

        %End subprogram
        function obj=Endsub(obj)
            obj.Code=cat(1,obj.Code,"M99");
            obj.Code=cat(1,obj.Code,"%");
        end

        % set parameters, #num>#100 is global value,integer
        function obj=setparam_int(obj,location,value)
            code_add="#"+num2str(location)+"="+num2str(value)+".";
            obj.Code=cat(1,obj.Code,code_add);
        end

        % set parameters, #num>#100 is global value,double 
        function obj=setparam_double(obj,location,value)
            code_add="#"+num2str(location)+"="+num2str(value);
            obj.Code=cat(1,obj.Code,code_add);
        end

        %G01
        function obj=G01(obj,Mode,Position)
            code_add=Mode+"G01"+Position;
            obj.Code=cat(1,obj.Code,code_add);
        end

        function obj=G01_FPR(obj,Position,Feed)
            code_add="G01"+"G99"+Position+"F"+num2str(Feed);
            obj.Code=cat(1,obj.Code,code_add);
        end

        function obj=G01_FPM(obj,Position,Feed)
            code_add="G01"+"G98"+Position+"F"+num2str(Feed);
            obj.Code=cat(1,obj.Code,code_add);
        end
        %G0
        function obj=G0(obj,Mode,Position)
            code_add=Mode+"G0"+Position;
            obj.Code=cat(1,obj.Code,code_add);
        end

        %Set tool
        function obj=Toolset(obj,toolnum)
            code_add="T"+num2str(toolnum)+"M6";
            obj.Code=cat(1,obj.Code,code_add);            
        end

        %Spindle on/off
        function obj=Spindle(obj,speed,mode)
            switch mode
                case "on"
                    code_add="S"+num2str(speed)+"M3";
                case "off"
                    code_add="M5";
            end
            obj.Code=cat(1,obj.Code,code_add);            
        end

        %Spindle Lock
        function obj=Lock_Spindle(obj,mode)
            switch mode 
                case "Lock"
                    code_add="M86";
                case "Unlock"
                    code_add="M87"

            end
            obj.Code=cat(1,obj.Code,code_add);
        end

        %Spindle on/off
        function obj=Local_Offset(obj,offset,mode)
            switch mode
                case "on"
                    code_add="G52"+offset;
                case "off"
                    code_add="G52"+"X0Y0Z0";
            end
            obj.Code=cat(1,obj.Code,code_add);            
        end

        

        %Add Comments
        function obj=AddComment(obj,comment)
            code_add=comment;
            obj.Code=cat(1,obj.Code,code_add);
        end

        function obj=OrizinReturn(obj,ax1,ax2)
        switch ax2
            case "None"
                code_add="G28"+ax1+"0"
                obj.Code=cat(1,obj.Code,code_add);
            otherwise
                code_add="G28"+ax1+"0"+ax2+"0"
                obj.Code=cat(1,obj.Code,code_add);                
        end
        end

        function obj=setCordinate(obj,number)
            code_add="N1"+"G"+num2str(number)+"M41";
            obj.Code=cat(1,obj.Code,code_add);
        end

        function obj=cancelParams(obj)
            code_add="G00G40G97G99M05";
            obj.Code=cat(1,obj.Code,code_add);
        end

        function obj=ATCcycle(obj,toolnum,compnum,nexttool)
            code_add="G340"+"T"+toolnum+compnum+"A"+num2str(nexttool);
            obj.Code=cat(1,obj.Code,code_add);
        end

        function obj=EndCode(obj)
            code_add="M41";
            obj.Code=cat(1,obj.Code,code_add);
            code_add="M01";
            obj.Code=cat(1,obj.Code,code_add);
            code_add="M30";
            obj.Code=cat(1,obj.Code,code_add);
            code_add="%";
            obj.Code=cat(1,obj.Code,code_add);
        end

        function obj=OffsetConv(obj,deg);
            code_add="G342B"+num2str(deg);
            obj.Code=cat(1,obj.Code,code_add);            
        end





    end
end
   