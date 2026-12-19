function C = quat_to_dcm(q)
%QUAT_TO_DCM Quaternion -> direction cosine matrix (body to inertial).
%   q = [w x y z] unit quaternion, convention v_inertial = C * v_body.

w = q(1); x = q(2); y = q(3); z = q(4);
C = [ 1-2*(y^2+z^2)   2*(x*y-w*z)    2*(x*z+w*y);
      2*(x*y+w*z)     1-2*(x^2+z^2)  2*(y*z-w*x);
      2*(x*z-w*y)     2*(y*z+w*x)    1-2*(x^2+y^2) ];
end
