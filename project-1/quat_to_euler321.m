function e = quat_to_euler321(q, R_I_L)
%QUAT_TO_EULER321 3-2-1 Euler angles of the body relative to the orbit frame.
%   q     = [w x y z] unit quaternion, body -> inertial.
%   R_I_L = 3x3 matrix whose COLUMNS are the LVLH orbit-frame axes expressed
%           in the inertial frame: [x_L y_L z_L] with
%           x_L = velocity direction (roll axis),
%           y_L = z_L x x_L (pitch axis, = minus orbit normal),
%           z_L = nadir direction (yaw axis).
%   e = [phi; theta; psi] in radians (roll, pitch, yaw).

C_B_I = quat_to_dcm(q);      % R_I<-B (body -> inertial)
R_B_L = C_B_I.' * R_I_L;     % R_B<-L (LVLH -> body components)

phi   =  atan2(R_B_L(2,3), R_B_L(3,3));
theta = -asin(max(-1,min(1, R_B_L(1,3))));
psi   =  atan2(R_B_L(1,2), R_B_L(1,1));
e = [phi; theta; psi];
end
