%% run_acceleration.m - Acceleration run + analytical validation
% Loads the parameters, runs the model and compares the simulated top speed
% with the theoretical one (F_drive = F_aero + F_roll).

clear; clc; close all;

params_base;                               % load env, veh, sim_cfg
out = sim('RaceCar', 'StopTime', num2str(sim_cfg.t_stop));

% Logged signals (right-click on the signal -> Log Selected Signals)
v = out.logsout.get('v').Values;           % [m/s]
x = out.logsout.get('x').Values;           % [m]

%% Analytical validation: theoretical top speed
F_roll    = veh.Crr * veh.m * env.g;
v_max_th  = sqrt((veh.F_drive - F_roll) / (0.5 * env.rho * veh.CdA));
v_max_sim = max(v.Data);
err_pct   = 100 * abs(v_max_sim - v_max_th) / v_max_th;

%% 0-100 km/h time
idx = find(v.Data >= 100/3.6, 1);
if isempty(idx)
    t_0_100 = NaN;
else
    t_0_100 = v.Time(idx);
end

fprintf('Theoretical top speed: %6.1f km/h\n', v_max_th * 3.6);
fprintf('Simulated top speed  : %6.1f km/h (error %.2f %%)\n', v_max_sim * 3.6, err_pct);
fprintf('0-100 km/h time      : %6.2f s\n', t_0_100);
% Note: in 30 s the speed approaches the asymptote but does not fully reach
% it; increase sim_cfg.t_stop to reduce the error.

%% Plots
figure('Name', 'Acceleration - Level 0');

subplot(2,1,1);
plot(v.Time, v.Data * 3.6, 'LineWidth', 1.5); hold on;
yline(v_max_th * 3.6, '--', 'Theoretical v_{max}');
grid on; xlabel('Time [s]'); ylabel('Speed [km/h]');
title('Speed');

subplot(2,1,2);
plot(x.Time, x.Data, 'LineWidth', 1.5);
grid on; xlabel('Time [s]'); ylabel('Distance [m]');
title('Distance travelled');
