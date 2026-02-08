% --------------------------
% Main Optimization Script
% --------------------------
clear; clc; warning('off'); tic;

% === Load Initial Data ===
load('05000-05002-changecbefore-250326.mat');
load('stand_gear.mat');
load('./compare/flankdimension.mat');

% === Initial Cutter Info ===
cutter_center = [0 0 0];
cutter_axis_vector = [1 0 0];
RC = eye(3);

% === Initial Parameters ===
cradle.C = [0.645338822089533, -0.055665869422324, -1.519190382523047e-04, -0.002108567172216, 9.759833858808526e-05, 6.945378979702505e-04];
x0 = cradle.C;

% === Stage 1: Global Search with patternsearch ===
lb = x0 - [0.1, 0.01, 0.001, 0.001, 0.0001, 0.0001];
ub = x0 + [0.1, 0.01, 0.001, 0.001, 0.0001, 0.0001];

options1 = optimoptions('patternsearch', ...
    'Display', 'iter', ...
    'UseParallel', false, ...
    'UseCompletePoll', true, ...
    'UseCompleteSearch', true);

% fprintf('--- Stage 1: Global Search (patternsearch) ---\n');
% [x_stage1, fval1] = patternsearch(@(x) optimize_c_function(x, cradle, gear, cutter, cutter_center, cutter_axis_vector, machineset, RC), ...
%                                   x0, [], [], [], [], lb, ub, [], options1);

% === Stage 2: Local Refinement with fminsearch ===
options2 = optimset('Display','iter','TolX',1e-6,'TolFun',1e-6,'MaxIter',200);

fprintf('\n--- Stage 2: Local Refinement (fminsearch) ---\n');
[x_opt, fval] = fminsearch(@(x) optimize_c_function(x, cradle, gear, cutter, cutter_center, cutter_axis_vector, machineset, RC), x0, options2);

% === Final Output ===
toc;
disp('--- Optimization Complete ---');
disp('Optimal coefficients:');
disp(x_opt);
disp(['Final Loss: ', num2str(fval)]);


% --------------------------
% Objective Function
% --------------------------
function loss = optimize_c_function(x, cradle, gear0, cutter0, cutter_center, cutter_axis_vector, machineset, RC)
    cradle.C = x;
    gear = gear0; cutter = cutter0;

    % Step 1: Convex flank
    [gear, cutter] = O5003O5004_fast(cradle, gear, cutter, cutter_center, cutter_axis_vector, machineset, RC);

    % Step 3: Compare and get loss
    loss = compare_surf_function(gear);
    % disp(['x = ', num2str(x), ' | Loss = ', num2str(loss)]);
end


% --------------------------
% Compare Function
% --------------------------
function loss = compare_surf_function(gear)
    load stand_gear.mat
    load('./compare/flankdimension.mat');

    M1 = makehgtform('translate',-centerpn,'zrotate',1.05*pi);
    [gearXnn,gearYnn,gearZnn]=extract_machined_shape(gear);
    SGA_0=M1*[stand_gear_aligned, ones(size(stand_gear_aligned,1),1)]';
    SGA=SGA_0(1:3,:)';

    M2 = makehgtform('translate',[0 0 -(35-12.46)]);
    geare = (M2*[gearXnn(:),gearYnn(:),gearZnn(:),ones(numel(gearXnn),1)]')';
    M3 = makehgtform('yrotate', -0.25*pi);
    gear_f = (M3*[geare(:,1:3), ones(size(geare,1),1)]')';

    [SGAr_leftx, ~, SGAr_rightx] = segment_gear(gear_f);
    [nR, nC, ~] = size(convexflank);

    SGA_leftx = reshape(convexflank, [], 3);
    xrange = min(SGAr_leftx(:,1)):0.01:max(SGAr_leftx(:,1));
    zrange = min(SGAr_leftx(:,3)):0.01:max(SGAr_leftx(:,3));
    [xv,zv] = meshgrid(xrange, zrange);
    yvr = griddata(SGAr_leftx(:,1),SGAr_leftx(:,3),SGAr_leftx(:,2),xv,zv);
    SGAr_leftxdense = [xv(:), yvr(:), zv(:)];

    SGA_rightx = reshape(concaveflank, [], 3);
    xrange = min(SGAr_rightx(:,1)):0.01:max(SGAr_rightx(:,1));
    zrange = min(SGAr_rightx(:,3)):0.01:max(SGAr_rightx(:,3));
    [xv,zv] = meshgrid(xrange, zrange);
    yvr = griddata(SGAr_rightx(:,1),SGAr_rightx(:,3),SGAr_rightx(:,2),xv,zv);
    SGAr_rightxdense = [xv(:), yvr(:), zv(:)];

    IdxL = knnsearch(SGAr_leftxdense, SGA_leftx);
    IdxR = knnsearch(SGAr_rightxdense, SGA_rightx);
    IdxR = knnsearch(SGAr_rightxdense, SGA_rightx);

    distancesL = sqrt(sum((SGAr_leftxdense(IdxL,:) - SGA_leftx).^2, 2));
    distancesR = sqrt(sum((SGAr_rightxdense(IdxR,:) - SGA_rightx).^2, 2));

    loss = sum(distancesL + distancesR);
end

function [gear, cutter] = O5003O5004_fast(cradle, gear, cutter, cutter_center, cutter_axis_vector, machineset, RC)
    cradle.sixcof = factorial(1:6);

    if ~isfield(cradle, "gearangle")
        cradle.gearangle = deg2rad(0);
    end
    if ~isfield(cradle, "cutteranglei0")
        cradle.cutteranglei0 = 0;
    end

    gearzmin = min(gear.Z(:));

    %% ---------- Step 1: Convex Flank ----------
    [gear, cutter, cutter_center] = process_flank(gear, cutter, cutter_center, cradle, machineset, RC, 'convex', gearzmin);

    %% ---------- Step 2: Concave Flank ----------
    [gear, cutter, cutter_center] = process_flank(gear, cutter, cutter_center, cradle, machineset, RC, 'concave', gearzmin, cutter_axis_vector);
end

%% ----------------- 通用 flank 加工流程 -----------------
function [gear, cutter, cutter_center] = process_flank(gear, cutter, cutter_center, cradle, machineset, RC, mode, gearzmin, cutter_axis_vector)
    if nargin < 9
        cutter_axis_vector = [1, 0, 0]; % default for convex
    end

    if strcmp(mode, 'convex')
        rot_range = deg2rad([0, -20]);
        rot_step = deg2rad(-0.1);
    else
        rot_range = deg2rad([0, 20]);
        rot_step = deg2rad(0.1);
    end

    angles = rot_range(1):rot_step:rot_range(2);
    num_steps = length(angles);
    gear_angles = cradle.gearangle + angles;
    gear_angles_pow = bsxfun(@power, gear_angles(:), 1:6);  % Nx6
    cutter_angles = cradle.cutteranglei0 + (cradle.C(:)' ./ cradle.sixcof) * gear_angles_pow'; % 1xN
    cutter_angles = cutter_angles(:);
    cradle.gearcutterrela = [gear_angles(:), cutter_angles];

    for i = 2:num_steps
        g_ang = rad2deg(cradle.gearcutterrela(i,1));
        c_ang = rad2deg(cradle.gearcutterrela(i,2));

        g_temp = gear;
        c_temp = cutter;
        cc_temp = cutter_center;

        g_temp = apply_rotation_z(g_temp, g_ang);
        c_temp = apply_rotation_vector(c_temp, cradle.centerpoint, c_ang, cradle.vector);
        cc_temp = rotate_point(cc_temp, cradle.centerpoint, c_ang, cradle.vector);

        [c_temp, g_temp] = cut_overlap_y_fast(c_temp, g_temp, machineset);
        g_temp.Z(g_temp.Z < gearzmin) = NaN;

        c_temp = apply_rotation_vector(c_temp, cradle.centerpoint, -c_ang, cradle.vector);
        cc_temp = rotate_point(cc_temp, cradle.centerpoint, -c_ang, cradle.vector);
        g_temp = apply_rotation_z(g_temp, -g_ang);

        gear = g_temp;
        cutter = c_temp;
        cutter_center = cc_temp;
    end
end

%% ------------------ 附属函数 ------------------
function gear = apply_rotation_z(gear, angle_deg)
    R = makehgtform('zrotate', deg2rad(angle_deg));
    pts = [gear.X(:), gear.Y(:), gear.Z(:)] * R(1:3,1:3)';
    gear.X = reshape(pts(:,1), size(gear.X));
    gear.Y = reshape(pts(:,2), size(gear.Y));
    gear.Z = reshape(pts(:,3), size(gear.Z));
end

function cutter = apply_rotation_vector(cutter, center, angle_deg, axis)
    R = axang2rotm([axis(:)' deg2rad(angle_deg)]);
    pts = [cutter.X(:), cutter.Y(:), cutter.Z(:)] - center(:)';
    pts = (R * pts')';
    pts = pts + center(:)';
    cutter.X = reshape(pts(:,1), size(cutter.X));
    cutter.Y = reshape(pts(:,2), size(cutter.Y));
    cutter.Z = reshape(pts(:,3), size(cutter.Z));
end

function pt = rotate_point(pt, center, angle_deg, axis)
    R = axang2rotm([axis(:)' deg2rad(angle_deg)]);
    pt = (R * (pt(:) - center(:)))' + center(:)';
end

function [cutter, gear] = cut_overlap_y_fast(cutter, gear, machineset)
    angle = rad2deg(machineset.machinerootangle);
    cutter = apply_rotation_y(cutter, -angle);
    gear = apply_rotation_y(gear, -angle);

    persistent F_interp
    if isempty(F_interp)
        F_interp = scatteredInterpolant(cutter.Y(:), cutter.Z(:), cutter.X(:), 'linear', 'none');
    else
        F_interp.Points = [cutter.Y(:), cutter.Z(:)];
        F_interp.Values = cutter.X(:);
    end

    Xi = F_interp(gear.Y, gear.Z);
    index = gear.X > Xi;
    gear.X(index) = Xi(index);

    cutter = apply_rotation_y(cutter, angle);
    gear = apply_rotation_y(gear, angle);
end

function obj = apply_rotation_y(obj, angle_deg)
    R = makehgtform('yrotate', deg2rad(angle_deg));
    pts = [obj.X(:), obj.Y(:), obj.Z(:)] * R(1:3,1:3)';
    obj.X = reshape(pts(:,1), size(obj.X));
    obj.Y = reshape(pts(:,2), size(obj.Y));
    obj.Z = reshape(pts(:,3), size(obj.Z));
end