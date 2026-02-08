%% This file is used to create stl model
clc

% Get grid dimensions
[nRows, nCols] = size(cutter.X);

% Create triangular faces
faces = [];
for i = 1:(nRows-1)
    for j = 1:(nCols-1)
        % Vertex indices of the cell (top-left, top-right, bottom-left, bottom-right)
        v1 = sub2ind([nRows, nCols], i, j);       % Top-left
        v2 = sub2ind([nRows, nCols], i, j+1);     % Top-right
        v3 = sub2ind([nRows, nCols], i+1, j);     % Bottom-left
        v4 = sub2ind([nRows, nCols], i+1, j+1);   % Bottom-right
        
        % Define two triangles for the cell
        faces = [faces; v1, v2, v4;  % Triangle 1: top-left -> top-right -> bottom-right
                        v1, v4, v3]; % Triangle 2: top-left -> bottom-right -> bottom-left
    end
end
% DT = delaunayTriangulation(PC);
% % tri = shp.Triangulation;
% % TR = triangulation(DT,PC);
% % triplot(TR)
% % Extract the triangulated faces and vertices
% faces = DT.ConnectivityList;  % Triangle face indices
% vertices = DT.Points;         % Vertex coordinates
TR = triangulation(faces, [reshape(cutter.X,[],1), reshape(cutter.Y,[],1), reshape(cutter.Z,[],1)]);
% % Visualize the surface
% figure(3)
% trisurf(faces, cutter.X, cutter.Y, cutter.Z, 'FaceColor', 'cyan');
% axis equal;

% Write to STL
stlwrite( TR,'real_cutter3d_2.stl');