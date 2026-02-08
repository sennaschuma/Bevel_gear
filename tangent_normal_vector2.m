function [T, N_vec]=tangent_normal_vector2(s)
% tangent vector
% compute finite differences for interior points
N=size(s,1);
T=nan(N,3);
for i=2:N-1
    deltas=s(i+1,:)-s(i-1,:);
    T(i,:)=deltas/norm(deltas);
end
% Handle endpoints using forward and backward differences
T(1, :) = (s(2, :) - s(1, :)) / norm(s(2, :) - s(1, :));
T(N, :) = (s(N, :) - s(N-1, :)) / norm(s(N, :) - s(N-1, :));

% T = sortrows(T,1);
% vertical vector of the plane
vnplane=cross(T(1, :),T(N, :));
% initialize normal vector
N_vec = zeros(N, 3);

% Compute finite differences of normal vectors in the plane
for i = 2:N-1
    vninplane = cross(vnplane,T(i,:));
    if vninplane ~= 0
        N_vec(i, :) = vninplane / norm(vninplane);
    else
        N_vec(i, :) = [0, 0, 0]; % Handle zero derivative
    end
end
% Handle endpoints using forward and backward differences
vninplane1 = cross(vnplane,T(1,:));
if vninplane1 ~= 0
    N_vec(1, :) = vninplane1 / norm(vninplane1);
else
    N_vec(1, :) = [0, 0, 0];
end

vninplanen = cross(vnplane,T(N,:));
if vninplanen ~= 0
    N_vec(N, :) = vninplanen / norm(vninplanen);
else
    N_vec(N, :) = [0, 0, 0];
end
end