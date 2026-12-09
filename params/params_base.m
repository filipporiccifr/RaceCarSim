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

%% Geometry (Level 2: load transfer)
veh.L       = 1.53;   % [m]   wheelbase (FS rules: min. 1525 mm)
veh.h_cg    = 0.30;   % [m]   centre of gravity height, car + driver

%% Aerodynamics (Level 2: downforce)
veh.ClA          = 3.0;   % [m^2] lift (downforce) coefficient x frontal area
veh.aero_bal_f   = 0.45;  % [-]   fraction of downforce on the front axle

%% Tyres / traction
veh.mu      = 1.5;    % [-]   longitudinal friction coefficient (slick, FS)
veh.w_rear  = 0.55;   % [-]   static weight fraction on the rear (driven) axle

%% Lateral dynamics (Level 3: linear single-track model)
veh.a   = veh.L * veh.w_rear;        % [m] CG to front axle (derived from weight split)
veh.b   = veh.L * (1 - veh.w_rear);  % [m] CG to rear axle
veh.Iz  = 100;        % [kg*m^2] yaw moment of inertia, car + driver
veh.Cf  = 45000;      % [N/rad]  front axle cornering stiffness (both tyres)
veh.Cr  = 65000;      % [N/rad]  rear axle cornering stiffness (both tyres)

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

%% Brakes (Level 2)
brk.F_max  = 7000;             % [N] max total brake force the system can apply
brk.bias_f = 0.65;             % [-] fraction of brake force on the front axle

%% Driver - scenario: full throttle, then full braking to a stop
drv.v_brake = 100/3.6;         % [m/s] speed at which braking starts (Inf = never brake)
drv.v_stop  = 0.1;             % [m/s] simulation stops below this speed while braking

%% Lateral test scenario (Level 3: step steer at constant speed)
lat.vx      = 20;              % [m/s] constant forward speed
lat.delta   = 0.5*pi/180;      % [rad] road-wheel steer angle step (small: linear range)
lat.t_step  = 0.5;             % [s]   time of the steering step
lat.t_stop  = 3;               % [s]   simulation duration

%% Simulation
sim_cfg.t_stop  = 30;          % [s] simulation duration
sim_cfg.Ts_ctrl = 1e-3;        % [s] sample time of the discrete logic (driver, gearbox)
