function [distances,Pointsnear]=testknn(SGAr,SGA)
% --- Sample Data ---
pointClouds = SGAr;  % Large 3D point cloud
targetPoints = unique(SGA,'rows');  % Target points
% TP=pointCloud(targetPoints);
% mesht=pc2surfacemesh(TP,'ball-pivot');

% surfaceMeshShow(mesht)
% --- Parameters ---
K = 1;  % Number of nearest neighbors


% --- Find KNN ---
[idx, distances] = knnsearch(pointClouds, targetPoints, 'K', K);
Pointsnear=pointClouds(unique(idx),:);% the reason for the sparse dots

% % remesh the machined shape
% [X1, Y1] = meshgrid(linspace(min(Pointsnear(:,1)), max(Pointsnear(:,1)), 1000),...
%     linspace(min(Pointsnear(:,2)), max(Pointsnear(:,2)), 1000));
% Z1 = griddata(Pointsnear(:,1), Pointsnear(:,2), Pointsnear(:,3), X1, Y1, 'cubic'); 
% 
% Pointsnearr=[reshape(X1,[],1),reshape(Y1,[],1),reshape(Z1,[],1)];
% Pointsnearrmesh.X=X1;Pointsnearrmesh.Y=Y1;Pointsnearrmesh.Z=Z1;
% for i = 1:size(targetPoints, 1)
%     % Extract points and distances
%     nearbyIdx = idx(i, :);
%     nearbyDists = distances(i, :);
% 
%     % Remove duplicates by index
%     [uniqueIdx, ia] = unique(nearbyIdx, 'stable');
%     uniqueDists = nearbyDists(ia);
%     uniquePoints = pointClouds(uniqueIdx, :);
%     Pointsnear = [Pointsnear;uniquePoints];
%     dist=[dist;nearbyDists];
% 
%     % % --- Output ---
%     % fprintf('Target Point %d: [%f, %f, %f]\n', i, targetPoints(i, :));
%     % fprintf('Unique nearest points:\n');
%     % disp(table(uniquePoints(:,1), uniquePoints(:,2), uniquePoints(:,3), uniqueDists', ...
%     %     'VariableNames', {'X', 'Y', 'Z', 'Distance'}));
% 
% end

    % % --- Optional plot ---
    % figure;
    % % scatter3(pointClouds(:,1), pointClouds(:,2), pointClouds(:,3), 1, 'k'); 
    % hold on;
    % scatter3(Pointsnearr(:,1), Pointsnearr(:,2), Pointsnearr(:,3), 20, 'r', 'filled');
    % scatter3(targetPoints(:,1), targetPoints(:,2), targetPoints(:,3), 20, 'b', 'filled');
    % % title(sprintf('Unique Nearest Points to Target %d', i));
    % axis equal; grid on;
    % % legend('Total points','Nearest points','Simulated shape');
    % ylim([-17,17])
    % view([120,45])


    % mesht=pointcloud2surfacemesh(TP);
    % numvert=size(mesht.Vertices,1);
    % mindist=min(distances, [], 2);


end
