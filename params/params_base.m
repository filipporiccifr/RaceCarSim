%% params_base.m - Vehicle parameters
% Generic Formula Student car with a KTM 690 single-cylinder engine
% (20 mm intake restrictor). All values in SI units.
% Simulink blocks read only these variables: no numeric values are
% hard-coded inside the blocks.

%% Environment
env.g   = 9.81;     % [m/s^2] gravitational acceleration
env.rho = 1.225;    % [kg/m^3] air density

%% Vehicle
veh.m       = 280;    % [kg]  car (~200 kg) + driver (~80 kg)
veh.CdA     = 1.2;    % [m^2] drag coefficient x frontal area (with wings)
veh.Crr     = 0.015;  % [-]   rolling resistance coefficient
veh.r_wheel = 0.229;  % [m]   loaded tyre radius (18x6-10 tyre on 10" rim)

%% Tyres / traction (Level 1: static rear load only)
veh.mu      = 1.5;    % [-]   longitudinal friction coefficient (slick, FS)
veh.w_rear  = 0.55;   % [-]   static weight fraction on the rear (driven) axle

%% Level 0 only: constant traction force (replaced by the Powertrain)
veh.F_drive = 2500;   % [N]

%% Powertrain - KTM 690 LC4, restricted
% Representative full-throttle torque curve, scaled to published FS data
% (approx. 62 Nm @ 6000 rpm, 48.6 kW @ 8500 rpm). Not measured data.
pt.eng_rpm    = [2500 3000 4000 5000 6000 7000 8000 8500 9000];  % [rpm]
pt.eng_torque = [  40   45   54   59   62   61   58 54.6   50];  % [Nm]
pt.rpm_max    = 9000;          % [rpm] rev limiter

% Gearbox: KTM 690 Duke stock ratios (input:output teeth -> output/input)
pt.i_primary  = 79/36;                                   % [-] primary drive
pt.i_gear     = [35/14 28/16 28/21 23/21 22/23 20/23];  % [-] gears 1..6
pt.i_final    = 40/13;         % [-] chain final drive (example sprockets)
pt.eta        = 0.90;          % [-] driveline efficiency (gears + chain)

% Shift logic (with hysteresis to avoid gear hunting)
pt.rpm_upshift   = 8800;       % [rpm] shift up above this speed
pt.rpm_downshift = 4500;       % [rpm] shift down below this speed

%% Driver
drv.throttle = 1;              % [-] full throttle for the acceleration run

%% Simulation
sim_cfg.t_stop = 30;           % [s] simulation duration
