
function dx = quarter_car_ode(t, x, params, roadType)
% TWINRIDE-X QUARTER-CAR DYNAMIC MODEL
%
% State vector:
% x(1) = Body displacement (m)
% x(2) = Body velocity (m/s)
% x(3) = Wheel displacement (m)
% x(4) = Wheel velocity (m/s)

% Extract parameters
ms = params.ms;
mu = params.mu;

ks = params.ks;
cs = params.cs;
kt = params.kt;
ct = params.ct;

% Extract states
zs = x(1);
zsd = x(2);

zu = x(3);
zud = x(4);

% Road displacement
zr = road_profile(t, roadType, params);

% Suspension spring force
Fs = ks * (zu - zs);

% Suspension damping force
Fd = cs * (zud - zsd);

% Tire forces
Ft = kt * (zr - zu);
Ftd = ct * (0 - zud);

% Sprung mass acceleration
zsdd = (Fs + Fd) / ms;

% Unsprung mass acceleration
zudd = (-Fs - Fd + Ft + Ftd) / mu;

% State derivatives
dx = zeros(4,1);

dx(1) = zsd;
dx(2) = zsdd;

dx(3) = zud;
dx(4) = zudd;

end
