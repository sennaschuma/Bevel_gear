%% Point cloud must have at least five points for pc2surfacemesh.
function mesh=pointcloud2surfacemesh(pc)
numPoints = pc.Count;
if numPoints >= 5
    mesh = pc2surfacemesh(pc,'ball-pivot');
else
    mesh = struct('Vertices', [], 'Faces', []);
end
end