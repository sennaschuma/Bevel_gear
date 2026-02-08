function [x_smooth, y_smooth, z_smooth]=smoothcurve(indexrm, gear_fn)
%% smooth program
x_noisy=gear_fn(indexrm,1);
y_noisy=gear_fn(indexrm,2);
z_noisy=gear_fn(indexrm,3);
distances = sqrt(diff(x_noisy).^2 + diff(y_noisy).^2 + diff(z_noisy).^2);
t_dist = [0; cumsum(distances)];  % arc-length based parameter (length N)

% We'll use t_dist as the parameter (t). 
% If your points are not sequential, you'd need to fix that first.

%% 3) Fit smoothing splines in each dimension

% The MATLAB function "csaps" is a cubic smoothing spline:
%   csaps(t, data, p)
% where p is the smoothing parameter (0 -> oversmooth, 1 -> interpolating).
% We'll choose p ~ 0.99 for a near-interpolation with slight smoothing.

p = 0.01;

% Fit each dimension:
sx = csaps(t_dist, x_noisy, p);
sy = csaps(t_dist, y_noisy, p);
sz = csaps(t_dist, z_noisy, p);

% Evaluate the splines on a finer parameter grid
% ng = length(t_dist);% grid of standgear
ng = 27;
t_fine = linspace(t_dist(1), t_dist(end), ng);
x_smooth = fnval(sx, t_fine);
y_smooth = fnval(sy, t_fine);
z_smooth = fnval(sz, t_fine);
end