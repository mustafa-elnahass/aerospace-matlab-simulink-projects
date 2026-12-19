function dxdt = project2_deriv(t, x, p)
%PROJECT2_DERIV Linearized gravity-gradient attitude dynamics (Final Project 2).
%   Implements the project-sheet matrix equation:
%     Ix*(phidd - w0*psidot) + (Iy-Iz)*(w0^2*phi + w0*psidot) = 3*w0^2*(Iz-Iy)*phi
%     Iy*thetadd                             = 3*w0^2*(Iz-Ix)*theta
%     Iz*(psidd  + w0*phidot) + (Iy-Ix)*(w0^2*psi - w0*phidot) = 0
%   rearranged into explicit second derivatives:
%     phidd   = [ c*w0*psidot - 4*w0^2*(Iy-Iz)*phi   ] / Ix
%     thetadd =   3*w0^2*(Iz-Ix)*theta               / Iy
%     psidd   = [ -c*w0*phidot - w0^2*(Iy-Ix)*psi    ] / Iz
%   with c = Ix + Iz - Iy ( = 0 for the given inertias ).
%   State x = [phi; theta; psi; phidot; thetadot; psidot] in RADIANS.

phi = x(1); th = x(2); ps = x(3);
pd  = x(4); td = x(5); psd = x(6);
Ix = p.I(1); Iy = p.I(2); Iz = p.I(3);
w0 = p.omega_orb;
c  = Ix + Iz - Iy;

phidd = ( c*w0*psd  - 4*w0^2*(Iy-Iz)*phi ) / Ix;
thdd  = ( 3*w0^2*(Iz-Ix)*th )              / Iy;
psdd  = ( -c*w0*pd  - w0^2*(Iy-Ix)*ps )    / Iz;

dxdt = [pd; td; psd; phidd; thdd; psdd];
end
