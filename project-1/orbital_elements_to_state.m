function y0 = orbital_elements_to_state(a, e, inc, raan, argp, nu, mu)
%ORBITAL_ELEMENTS_TO_STATE Keplerian elements -> Cartesian state (ECI).
%   inc, raan, argp, nu in degrees; a, e dimensionless/km; mu in km^3/s^2.
%   y0 = [r(3); v(3)] in [km; km/s], classical perifocal -> ECI rotation
%   R = Rz(RAAN) * Rx(inc) * Rz(argp).

inc  = deg2rad(inc);  raan = deg2rad(raan);
argp = deg2rad(argp); nu   = deg2rad(nu);

p = a*(1 - e^2);                              % semi-latus rectum [km]
r_pf = p/(1 + e*cos(nu)) * [cos(nu); sin(nu); 0];
v_pf = sqrt(mu/p)        * [-sin(nu); e + cos(nu); 0];

cO = cos(raan); sO = sin(raan);
ci = cos(inc);  si = sin(inc);
cw = cos(argp); sw = sin(argp);
R = [cO -sO 0; sO cO 0; 0 0 1] * ...
    [1 0 0; 0 ci -si; 0 si ci] * ...
    [cw -sw 0; sw cw 0; 0 0 1];

y0 = [R*r_pf; R*v_pf];
end
