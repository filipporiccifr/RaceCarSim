%% run_brake_bias_sweep.m - Level 2: optimal brake bias for 100-0 km/h
% Repeats the braking manoeuvre for a range of front brake bias values and
% finds the one giving the shortest braking distance. The result is
% compared with the ideal (variable) brake distribution lower bound.

clear; clc; close all;

params_base;                                    % load env, veh, pt, brk, drv, sim_cfg
bias_list = 0.60:0.01:0.85;                     % [-] front brake bias values
d_brake   = nan(size(bias_list));               % [m] braking distance
lim_main  = nan(size(bias_list));               % [-] axle limiting most of the time

for i = 1:numel(bias_list)
    brk.bias_f = bias_list(i);                  % read by the model at sim start
    out  = sim('RaceCar', 'StopTime', num2str(sim_cfg.t_stop));
    logs = out.logsout;

    [t_x, x    ] = getSignal(logs, 'x');
    [t_b, brake] = getSignal(logs, 'brake');
    [t_l, lim  ] = getSignal(logs, 'lim_axle');

    idx_b0 = find(brake > 0.5, 1);
    if isempty(idx_b0)
        [t_v, v] = getSignal(logs, 'v');
        warning(['bias %.2f: braking never started. Simulation ended at t = %.2f s ' ...
                 'with max speed %.1f km/h.'], bias_list(i), t_v(end), max(v)*3.6);
        continue                                % skip this bias value
    end
    t_b0        = t_b(idx_b0);
    d_brake(i)  = x(end) - interp1(t_x, x, t_b0);
    lim_main(i) = mode(lim(t_l >= t_b0));
    fprintf('bias %.2f -> %6.2f m\n', bias_list(i), d_brake(i));
end

[d_best, i_best] = min(d_brake);
bias_best        = bias_list(i_best);

%% Analytical lower bound (ideal brake distribution)
v0      = drv.v_brake;
v_ref   = linspace(drv.v_stop, v0, 20000);
D_ref   = 0.5*env.rho*veh.ClA*v_ref.^2;
Fres    = 0.5*env.rho*veh.CdA*v_ref.^2 + veh.Crr*veh.m*env.g;
d_ideal = (veh.mu*(veh.m*env.g + D_ref) + Fres) / veh.m;
x_ideal = trapz(v_ref, v_ref ./ d_ideal);

fprintf('\nOptimal front bias       : %.2f\n', bias_best);
fprintf('Shortest braking distance: %.2f m\n', d_best);
fprintf('Ideal-bias lower bound   : %.2f m (+%.1f %%)\n', x_ideal, 100*(d_best/x_ideal - 1));

%% Figure - braking distance vs brake bias
figure('Name', 'Brake bias sweep');
is_r = lim_main == 2;  is_f = lim_main == 1;
plot(100*bias_list, d_brake, 'k-', 'LineWidth', 1); hold on;
h_r = plot(100*bias_list(is_r), d_brake(is_r), 'o', 'MarkerFaceColor', [0.85 0.33 0.10]);
h_f = plot(100*bias_list(is_f), d_brake(is_f), 's', 'MarkerFaceColor', [0.00 0.45 0.74]);
yline(x_ideal, '--', 'Ideal brake distribution');
h_o = plot(100*bias_best, d_best, 'kp', 'MarkerSize', 14, 'MarkerFaceColor', 'y');
grid on; xlabel('Front brake bias [%]'); ylabel('Braking distance 100-0 km/h [m]');
title(sprintf('Optimal bias: %.0f %% front, %.1f m', 100*bias_best, d_best));
legend([h_r h_f h_o], {'Rear axle limiting', 'Front axle limiting', 'Optimum'}, ...
       'Location', 'north');

docs_dir = fullfile(currentProject().RootFolder, 'docs');
exportgraphics(gcf, fullfile(docs_dir, 'level2_bias_sweep.png'), 'Resolution', 150);

%% Local functions
function [t, d] = getSignal(logs, name)
% Return time and data of a logged signal (first match if logged twice)
if ~any(strcmp(logs.getElementNames, name))
    error(['Signal ''%s'' is not logged. Name the line ''%s'' and enable ' ...
           'logging on it (right-click -> Log Selected Signals).\n' ...
           'Logged signals: %s'], name, name, strjoin(logs.getElementNames, ', '));
end
el = logs.getElement(name);
if isa(el, 'Simulink.SimulationData.Dataset')
    el = el{1};
end
t = el.Values.Time;
d = squeeze(el.Values.Data);
end
