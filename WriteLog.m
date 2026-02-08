function [Log]=WriteLog(Log,center,Bangle,Cangle,comment)
log_temp={center,Bangle,Cangle,comment};
Log=[Log;log_temp];
end