function [t, F] = mySimFun(feed)
    % feed is a scalar
    % call your program here:
    % generating process
    ucg_main;% input feed
        
    F = sqrt(Fx.^2 + Fy.^2 + Fz.^2);
end