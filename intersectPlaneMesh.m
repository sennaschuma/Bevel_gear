function [segments,angleIntersect] = intersectPlaneMesh(n, p0, V, F, N, tol)
%INTERSECTPLANEMESH  Find intersection between a plane and a triangulated surface.
%
%  n     = plane normal vector [nx ny nz]
%  p0    = a point on the plane [x0 y0 z0]
%  V     = Nx3 vertex array
%  F     = Mx3 face array (triangle indices into V)
%  tol   = small tolerance for "on-plane" check (optional, e.g. 1e-9)
%
%  segments  = Px3 array of line segments. For each of the P segments:


if nargin < 6 % input factor number
    tol = 1e-9;
end

% Plane constant d = n dot p0
d = dot(n, p0);

% Preallocate a cell array to collect segment endpoints
segmentsCell = {};
% Preallocate angle array
angleIntersect= [];

% Loop over each face
for faceIdx = 1:size(F,1)
    % % edge normal x surface normal
    % Ni=N(faceIdx,:);

    % Extract the 3 vertices of this face
    v1 = V(F(faceIdx,1), :);
    v2 = V(F(faceIdx,2), :);
    v3 = V(F(faceIdx,3), :);
    
    % Signed distances to the plane
    D1 = dot(n, v1) - d;
    D2 = dot(n, v2) - d;
    D3 = dot(n, v3) - d;
    
    % Check how many sign changes we have
    signs = [D1, D2, D3];
    
    % If all positive or all negative => no intersection
    if all(signs >  tol) || all(signs < -tol)
        continue;
    end
    
    % Otherwise, find edges that cross the plane
    ptsIntersect = [];
    vert = {v1,v2,v3};
    dist = [D1, D2, D3];
    
    % Edges: (v1->v2), (v2->v3), (v3->v1)
    edgeIdxPairs = [1 2; 2 3; 3 1];
    
    for e = 1:3
        i1 = edgeIdxPairs(e,1);
        i2 = edgeIdxPairs(e,2);
        
        if dist(i1)*dist(i2) < -tol^2
            % The edge crosses the plane
            % param t for intersection on v_i1 + t*(v_i2 - v_i1)
            t = (d - dot(n, vert{i1})) / dot(n, (vert{i2} - vert{i1}));
            Pi = vert{i1} + t*(vert{i2} - vert{i1});
            ptsIntersect = [ptsIntersect; Pi]; %#ok<AGROW>
        elseif abs(dist(i1))<tol && abs(dist(i2))<tol
            % Edge is on the plane (both endpoints), keep or skip based on your needs
            % Potentially the entire edge is on-plane if the face is partly co-planar
            Pi1 = vert{i1};
            Pi2 = vert{i2};
            ptsIntersect = [ptsIntersect; Pi1; Pi2]; %#ok<AGROW>
        elseif abs(dist(i1))<tol && dist(i2)*dist(i1) <= 0
            % One endpoint is on plane
            ptsIntersect = [ptsIntersect; vert{i1}]; %#ok<AGROW>
        elseif abs(dist(i2))<tol && dist(i1)*dist(i2) <= 0
            % Other endpoint is on plane
            ptsIntersect = [ptsIntersect; vert{i2}]; %#ok<AGROW>
        end
    end
    
    % Depending on the face, we might get 0,1,2 or more intersection points
    % Typically 2 distinct points => one segment
    if size(ptsIntersect,1) >= 2
        % Attempt to keep the first 2 distinct points
        % (In unusual cases, the face might be partially on-plane, producing >2)
        uniquePoints = uniquetol(ptsIntersect, tol, 'ByRows', true);
        % % rake angle
        % anglei=rad2deg(0.5*pi-acos(dot(n,Ni)/(norm(n)*norm(Ni))));
        % angleIntersect=[angleIntersect;anglei];
        
        if size(uniquePoints,1) == 2
            segmentsCell{end+1} = uniquePoints; %#ok<AGROW>
        elseif size(uniquePoints,1) > 2
            % This means the plane likely contains an entire edge or more
            % You might store them differently or handle as a special case
            % For demonstration, just store them as (p1, p2) anyway
            segmentsCell{end+1} = uniquePoints(1:2,:);
        end
    end
end

% Convert segmentsCell -> numeric array (Px2x3)
numSegments = length(segmentsCell);
segments = zeros(numSegments, 2, 3);
for i = 1:numSegments
    pts = segmentsCell{i}; % 2x3
    segments(i,1,:) = pts(1,:);
    segments(i,2,:) = pts(2,:);
end
segments=reshape(segments,[],3);
end


% % rake angle
% anglei=atan2(norm(cross([1,0,0],[0,1,0])),dot([1,0,0],[0,1,0]));
% angleIntersect=[angleIntersect;anglei];