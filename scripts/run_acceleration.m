%% run_acceleration.m - Level 1: acceleration run with powertrain
% Simulates a full-throttle standing start, computes the key performance
% indicators (0-100 km/h, 75 m Formula Student acceleration event, top
% speed) and validates the result against an analytical tractive-force
% envelope computed directly from the parameters.

clear; clc; close all;

params_base;                                    % load env, veh, pt, drv, sim_cfg
out  = sim('RaceCar', 'StopTime', num2str(sim_cfg.t_stop));
logs = out.logsout;

% Logged signals (right-click on the signal -> Log Selected Signals)
[t_v,   v   ] = getSignal(logs, 'v');           % [m/s]
[t_x,   x   ] = getSignal(logs, 'x');           % [m]
[t_g,   gear] = getSignal(logs, 'gear');        % [-]
[t_rpm, rpm ] = getSignal(logs, 'rpm');         % [rpm]
[t_F,   F_dr] = getSignal(logs, 'F_drive');     % [N]

%% Key performance indicators
t_0_100   = firstCrossing(t_v, v, 100/3.6);     % [s]
t_75m     = firstCrossing(t_x, x, 75);          % [s] FS acceleration event
v_75m     = interp1(t_v, v, t_75m);             % [m/s] speed at 75 m
v_max_sim = max(v);                             % [m/s]

%% Analytical reference: tractive force envelope and top speed
v_ref  = linspace(0.1, 45, 4000)';                          % [m/s]
F_res  = 0.5*env.rho*veh.CdA*v_ref.^2 + veh.Crr*veh.m*env.g; % [N] resistances
F_grip = veh.mu * veh.m * env.g * veh.w_rear;               % [N] traction limit

n_gears = numel(pt.i_gear);
F_gear  = nan(numel(v_ref), n_gears);                       % [N] force per gear
for k = 1:n_gears
    i_tot = pt.i_primary * pt.i_gear(k) * pt.i_final;
    rpm_k = v_ref * i_tot / veh.r_wheel * 60 / (2*pi);
    rpm_c = min(max(rpm_k, pt.eng_rpm(1)), pt.eng_rpm(end)); % clip like the model
    T_k   = interp1(pt.eng_rpm, pt.eng_torque, rpm_c);
    F_k   = T_k * i_tot * pt.eta / veh.r_wheel;
    F_k(rpm_k > pt.rpm_max) = NaN;                          % beyond the rev limiter
    F_gear(:,k) = F_k;
end
% Best gear, limited by grip. Note: min/max ignore NaN, so speeds where no
% gear is available (all gears beyond the limiter) are set back to NaN.
F_best = max(F_gear, [], 2);
F_env  = min(F_best, F_grip);
F_env(isnan(F_best)) = NaN;

% Theoretical top speed: highest speed where available force >= resistance
idx_ok   = find(F_env >= F_res);
v_max_th = v_ref(idx_ok(end));
err_pct  = 100 * abs(v_max_sim - v_max_th) / v_max_th;

fprintf('0-100 km/h time          : %6.2f s\n', t_0_100);
fprintf('75 m acceleration time   : %6.2f s (%.1f km/h at the line)\n', t_75m, v_75m*3.6);
fprintf('Theoretical top speed    : %6.1f km/h\n', v_max_th*3.6);
fprintf('Simulated top speed      : %6.1f km/h (error %.2f %%)\n', v_max_sim*3.6, err_pct);
fprintf('Traction limit (static)  : %6.0f N\n', F_grip);

%% Figure 1 - time histories
figure('Name', 'Acceleration run - time histories');

subplot(3,1,1);
plot(t_v, v*3.6, 'LineWidth', 1.5); hold on;
yline(v_max_th*3.6, '--', 'Theoretical v_{max}');
grid on; ylabel('Speed [km/h]'); title('Speed');

subplot(3,1,2);
stairs(t_g, gear, 'LineWidth', 1.5);
grid on; ylabel('Gear [-]'); ylim([0.5 n_gears+0.5]); title('Gear');

subplot(3,1,3);
plot(t_rpm, rpm, 'LineWidth', 1.5); hold on;
yline(pt.rpm_upshift, ':', 'Upshift', 'LabelVerticalAlignment', 'bottom');
yline(pt.rpm_max, '--', 'Limiter');
grid on; xlabel('Time [s]'); ylabel('Engine speed [rpm]'); title('Engine speed');

docs_dir = fullfile(currentProject().RootFolder, 'docs');
exportgraphics(gcf, fullfile(docs_dir, 'level1_time_histories.png'), 'Resolution', 150);

%% Figure 2 - tractive force diagram (analytical envelope vs simulation)
figure('Name', 'Tractive force diagram');
plot(v_ref*3.6, F_gear, 'LineWidth', 1); hold on;
yline(F_grip, 'k--', 'Traction limit');
plot(v_ref*3.6, F_res, 'k', 'LineWidth', 1.5);
v_at_F = interp1(t_v, v, t_F);                          % simulated speed at F samples
plot(v_at_F*3.6, F_dr, 'r.', 'MarkerSize', 6);
grid on; xlabel('Speed [km/h]'); ylabel('Force [N]');
title('Tractive force: analytical envelope vs simulation');
legend([compose('Gear %d', 1:n_gears), {'Traction limit', 'Resistance', 'Simulation'}], ...
       'Location', 'northeast');
exportgraphics(gcf, fullfile(docs_dir, 'level1_force_diagram.png'), 'Resolution', 150);

%% Local functions
function [t, d] = getSignal(logs, name)
% Return time and data of a logged signal (first match if logged twice)
el = logs.getElement(name);
if isa(el, 'Simulink.SimulationData.Dataset')
    el = el{1};
end
t = el.Values.Time;
d = squeeze(el.Values.Data);
end

function t = firstCrossing(time, data, level)
% First time at which data reaches the given level (NaN if never)
idx = find(data >= level, 1);
if isempty(idx)
    t = NaN;
else
    t = time(idx);
end
end