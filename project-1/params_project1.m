function p = params_project1()
%PARAMS_PROJECT1 Parameters for Final Project 1 (spin-stabilized satellite)
%   Units: km, s, rad for attitude rates, kg*m^2 for inertia.
%   Scenario: satellite spin-stabilized about its x-axis (maximum inertia),
%   on an almost-circular orbit (a = 6678 km, e = 0.001, i = 40 deg).

p.mu   = 398600.4418;        % Earth gravitational parameter [km^3/s^2]

% --- Orbit elements (initial true anomaly = 0, i.e. starting at perigee) ---
p.a    = 6678;               % semi-major axis [km]
p.e    = 0.001;              % eccentricity [-]
p.inc  = 40;                 % inclination [deg]
p.raan = 0;                  % RAAN [deg]
p.argp = 0;                  % argument of perigee [deg]
p.nu0  = 0;                  % initial true anomaly [deg]

% --- Mass properties: spin about the MAXIMUM inertia axis -> stable spin ---
p.I    = [500 100 100];      % [Ix Iy Iz] [kg m^2]

% --- Initial body rates relative to the orbit frame ("spin method") ---
p.w0_deg = [5 0.01 0.01];    % [wx wy wz] [deg/s]
p.w0     = deg2rad(p.w0_deg);% [rad/s]

% --- Derived quantities ---
p.omega_orb = sqrt(p.mu/p.a^3);          % mean motion [rad/s]
p.T_orb     = 2*pi/p.omega_orb;          % orbital period [s]
p.tEnd      = 3*p.T_orb;                 % simulate 3 orbits [s]
p.kNutation = (p.I(1)-p.I(3))/p.I(2)*p.w0(1);  % body-rate nutation rate [rad/s]
p.cone_deg  = atand(norm(p.w0(2:3))/p.w0(1));  % nutation cone half-angle [deg]
end
