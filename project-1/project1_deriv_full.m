function dydt = project1_deriv_full(t, y, p)
%PROJECT1_DERIV_FULL Full nonlinear 6-DOF spin-stabilized satellite.
%   State y = [r(3); v(3); q(4); w_BI(3)]
%     r, v  : orbit position/velocity [km; km/s]
%     q     : unit quaternion [w x y z], body -> inertial
%     w_BI  : body angular velocity relative to INERTIAL frame [rad/s]
%   Dynamics: two-body orbit + Euler equations with gravity-gradient torque.
%   (t is unused; kept for ode45 compatibility.)

r = y(1:3); v = y(4:6); q = y(7:10); w = y(11:13);

% --- LVLH orbit frame: x = velocity, z = nadir, y = z x x ---
rn = norm(r);
xh = v/norm(v);
zh = -r/rn;
yh = cross(zh, xh);
R_I_L = [xh(:), yh(:), zh(:)];

% --- gravity-gradient torque in body frame: N = 3*mu/r^3 * n x (I n) ---
C     = quat_to_dcm(q);          % body -> inertial
R_B_L = C.' * R_I_L;             % LVLH -> body
n_B   = R_B_L(:,3);              % nadir unit vector in body frame
N_gg  = 3*p.mu/rn^3 * cross(n_B, p.I(:).*n_B);

% --- Euler equations (inertial rates): I*wdot + w x (I w) = N ---
Iw  = p.I(:).*w;
wdot = (N_gg - cross(w, Iw)) ./ p.I(:);

% --- quaternion kinematics: qdot = 1/2 * q (x) [0; w] ---
qdot = 0.5 * quat_mul_local(q, [0; w]);

% --- orbit ---
rddot = -p.mu*r/rn^3;

dydt = [v; rddot; qdot; wdot];
end

% ---------- local helpers ----------
function q3 = quat_mul_local(q1, q2)
%Hamilton product q1 (x) q2, vectors [w x y z]
w1 = q1(1); x1 = q1(2); y1 = q1(3); z1 = q1(4);
w2 = q2(1); x2 = q2(2); y2 = q2(3); z2 = q2(4);
q3 = [ w1*w2 - x1*x2 - y1*y2 - z1*z2;
       w1*x2 + x1*w2 + y1*z2 - z1*y2;
       w1*y2 - x1*z2 + y1*w2 + z1*x2;
       w1*z2 + x1*y2 - y1*x2 + z1*w2 ];
end
