function [T, N_vec]=tangent_normal_vector(s)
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

T = sortrows(T,1);
% vertical vector
% initialize normal vector
N_vec = zeros(N, 3);
% Compute finite differences of tangent vectors
for i = 2:N-1
    delta_T = T(i+1, :) - T(i-1, :);
    norm_delta_T = norm(delta_T);
    if norm_delta_T ~= 0
        N_vec(i, :) = delta_T / norm_delta_T;
    else
        N_vec(i, :) = [0, 0, 0]; % Handle zero derivative
    end
end
% Handle endpoints using forward and backward differences
delta_T1 = T(2, :) - T(1, :);
norm_delta_T1 = norm(delta_T1);
if norm_delta_T1 ~= 0
    N_vec(1, :) = delta_T1 / norm_delta_T1;
else
    N_vec(1, :) = [0, 0, 0];
end

delta_TN = T(N, :) - T(N-1, :);
norm_delta_TN = norm(delta_TN);
if norm_delta_TN ~= 0
    N_vec(N, :) = delta_TN / norm_delta_TN;
else
    N_vec(N, :) = [0, 0, 0];
end
end