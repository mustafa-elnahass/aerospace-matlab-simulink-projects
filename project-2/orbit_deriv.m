function dydt = orbit_deriv(~, y, mu)
%ORBIT_DERIV Two-body orbit derivative (m*rddot = F with F = gravity only).
%   y = [r(3); v(3)] in [km; km/s].  rddot = -mu * r / |r|^3.

r = y(1:3); v = y(4:6);
dydt = [v; -mu*r/norm(r)^3];
end
