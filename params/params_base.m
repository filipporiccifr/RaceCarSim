%% params_base.m - Vehicle parameters
% All values in SI units. Simulink blocks read only these variables:
% no numeric values are hard-coded inside the blocks.
% Indicative Formula Student values: replace them with your own car's data.

%% Environment
env.g   = 9.81;     % [m/s^2] gravitational acceleration
env.rho = 1.225;    % [kg/m^3] air density

%% Vehicle - Level 0 (point mass)
veh.m   = 280;      % [kg]  car + driver mass
veh.CdA = 1.2;      % [m^2] drag coefficient x frontal area
veh.Crr = 0.015;    % [-]   rolling resistance coefficient

%% Traction - Level 0: constant force (replaced by the Powertrain from Level 1)
veh.F_drive = 2500; % [N]

%% Simulation
sim_cfg.t_stop = 30; % [s] simulation duration
