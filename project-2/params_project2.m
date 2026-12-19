function p = params_project2()
%PARAMS_PROJECT2 Parameters for Final Project 2 (gravity-gradient stabilized satellite)
%   Units: km, s, rad for angles/rates in the dynamics, kg*m^2 for inertia.
%   Scenario: nadir-pointing satellite passively stabilized by the gravity-
%   gradient torque in a ~500 km nearly circular orbit (i = 20 deg).
%   Inertia rule: the NADIR axis (body z) has the smallest moment of inertia
%   (Iz < Ix < Iy) which makes the Earth-pointing equilibrium stable.

p.mu   = 398600.4418;        % Earth gravitational parameter [km^3/s^2]

% --- Orbit elements ---
p.a    = 6371 + 500;         % semi-major axis [km]  (500 km altitude)
p.e    = 0.0001;             % eccentricity [-]
p.inc  = 20;                 % inclination [deg]
p.raan = 0;                  % RAAN [deg]
p.argp = 0;                  % argument of perigee [deg]
p.nu0  = 0;                  % initial true anomaly [deg]

% --- Mass properties [Ix Iy Iz] [kg m^2] ---
p.I    = [2000 3000 1000];

% --- Initial 3-2-1 Euler angles relative to the orbit frame and rates ---
p.phi0   = 1;    p.phi0_dot   = 0.05;   % roll   [deg], [deg/s]
p.theta0 = 2;    p.theta0_dot = 0.1;    % pitch  [deg], [deg/s]
p.psi0   = 0;    p.psi0_dot   = 0;      % yaw    [deg], [deg/s]

% --- Derived quantities ---
p.omega_orb = sqrt(p.mu/p.a^3);   % mean motion [rad/s]
p.T_orb     = 2*pi/p.omega_orb;   % orbital period [s]
p.tEnd      = 2*p.T_orb;          % simulate 2 orbits [s]
p.cCouple   = p.I(1)+p.I(3)-p.I(2);  % = 0 with these inertias -> equations decouple
end
