function R = rotationMatrix3D(theta, v)
% rotationMatrix3D constructs a 3x3 rotation matrix for a rotation 
% of angle theta about the 3D vector v.
%
% Usage:
%   R = rotationMatrix3D(theta, v)
% Inputs:
%   theta - Rotation angle in radians
%   v     - 3-element vector specifying the axis of rotation
%
% Output:
%   R     - 3x3 rotation matrix

    % Ensure v is a column vector and normalize
    v = v(:);
    v = v / norm(v);
    
    % Extract normalized components
    x = v(1);
    y = v(2);
    z = v(3);
    
    % Precompute sine and cosine
    c = cos(theta);
    s = sin(theta);

    % Construct the rotation matrix using Rodrigues' formula
    R = [ c + x^2*(1-c),     x*y*(1-c) - z*s,   x*z*(1-c) + y*s;
          y*x*(1-c) + z*s,   c + y^2*(1-c),     y*z*(1-c) - x*s;
          z*x*(1-c) - y*s,   z*y*(1-c) + x*s,   c + z^2*(1-c)   ];
end
