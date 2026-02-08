function R=rotatePlane(n1,n2)
%ROTATEPLANE  Compute the 3D rotation matrix taking normal n1 to normal n2.
%
%   R = ROTATEPLANE(n1, n2) returns a 3x3 rotation matrix R that rotates
%   the plane whose normal is n1 so that its normal aligns with n2.
%
%   Inputs: 
%       n1, n2 - 3x1 vectors (the original normal and the target normal)
%   Output:
%       R      - 3x3 rotation matrix

    % Normalize the input vectors
    n1 = n1(:) / norm(n1);
    n2 = n2(:) / norm(n2);

    % Check if they are already the same (or very close)
    if norm(n1 - n2) < 1e-10
        % No rotation needed
        R = eye(3);
        return;
    end

    % Check if they are opposite
    if norm(n1 + n2) < 1e-10
        % 180-degree rotation around any axis perpendicular to n1
        % For instance, pick an axis that is perpendicular to n1:
        % e.g., if n1 is not close to [1; 0; 0], cross with [1; 0; 0].
        dummy = [1; 0; 0];
        if abs(n1(1)) > 0.99
            dummy = [0; 1; 0];
        end
        v = cross(n1, dummy);
        v = v / norm(v);  % unit axis
        R = rotAxisAngle(v, pi); 
        return;
    end

    % Otherwise, general case
    v = cross(n1, n2);   % rotation axis (not necessarily unit)
    s = norm(v);         % sin(theta)
    c = dot(n1, n2);     % cos(theta)

    % Build rotation using Rodrigues formula
    v = v / s;  % unit axis
    R = rotAxisAngle(v, atan2(s, c));
end


function R = rotAxisAngle(axis, theta)
%ROTAXISANGLE  Construct 3x3 rotation about unit 'axis' by angle 'theta'.

    x = axis(1);
    y = axis(2);
    z = axis(3);

    c = cos(theta);
    s = sin(theta);

    % Skew-symmetric cross-product matrix for axis
    K = [  0  -z   y
           z   0  -x
          -y   x   0 ];

    % Rodrigues formula
    R = eye(3)*c + (1-c)*(axis*axis.') + K*s;
end