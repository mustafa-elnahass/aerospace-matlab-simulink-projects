function dydt = project1_deriv_slide(t, y, p)
%PROJECT1_DERIV_SLIDE "Slide-exact" Final Project 1 model.
%   Implements literally what the project sheet shows:
%     * orbit dynamics      m*rddot = F (two-body gravity)
%     * attitude dynamics   Euler equations for a rigid body with M = 0
%     * kinematics (linearized about the orbit frame):
%         wx = phidot - w0*psi
%         wy = thetadot - w0
%         wz = psidot  + w0*phi
%       integrated as  phidot = wx + w0*psi, thetadot = wy + w0,
%                      psidot = wz - w0*phi,  with w0 = sqrt(mu/a^3).
%   State y = [r(3); v(3); w(3); angles(3)]  [km; km/s; rad/s; rad]

r = y(1:3); v = y(4:6); w = y(7:9); ang = y(10:12);
Ix = p.I(1); Iy = p.I(2); Iz = p.I(3);
w0 = p.omega_orb;

% --- Euler equations, external torque M = 0 ---
wdot = [ -(Iz-Iy)*w(2)*w(3)/Ix;
         -(Ix-Iz)*w(3)*w(1)/Iy;
         -(Iy-Ix)*w(1)*w(2)/Iz ];

% --- linearized kinematics relative to the orbit frame ---
angdot = [ w(1) + w0*ang(3);
           w(2) + w0;
           w(3) - w0*ang(1) ];

% --- orbit ---
rddot = -p.mu*r/norm(r)^3;

dydt = [v; rddot; wdot; angdot];
end
