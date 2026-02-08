function WriteG(obj,Filename,extension)
            File=obj.Code;
            Filename=Filename+"."+extension;
            writematrix(File,Filename,"FileType","text");
end