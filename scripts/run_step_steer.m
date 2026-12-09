%% run_step_steer.m - Level 3: step steer with the linear single-track model
% Runs the Lateral_Harness model at several constant speeds and validates
% the Vehicle_Lateral subsystem against the analytical solution of the
% linear bicycle model:
%   - full transient yaw-rate response (matrix exponential)
%   - steady-state yaw-rate gain  r/delta = vx / (L + K*vx^2)
%   - natural frequency and damping from the eigenvalues

clear; clc; close all;

params_base;                                    % load env, veh, lat, ...
vx_list = [10 15 20 25 30];                     % [m/s] test speeds
n_v     = numel(vx_list);

% Understeer gradient [rad/(m/s^2)] and characteristic speed [m/s]
K   = veh.m/veh.L * (veh.b/veh.Cf - veh.a/veh.Cr);
v_ch = sqrt(veh.L / K);

r_ss_sim = nan(1, n_v);  r_ss_th = nan(1, n_v);
wn       = nan(1, n_v);  zeta    = nan(1, n_v);
max_err  = nan(1, n_v);

figure('Name', 'Step steer - yaw rate response');
tiledlayout(n_v, 1, 'TileSpacing', 'compact');

for i = 1:n_v
    vx     = vx_list(i);
    lat.vx = vx;                                % read by the model at sim start
    out    = sim('Lateral_Harness', 'StopTime', num2str(lat.t_stop));
    [t_r, r] = getSignal(out.logsout, 'r');

    % State-space form, x = [vy; r], u = delta
    A = [-(veh.Cf + veh.Cr)/(veh.m*vx),         -vx - (veh.a*veh.Cf - veh.b*veh.Cr)/(veh.m*vx);
         -(veh.a*veh.Cf - veh.b*veh.Cr)/(veh.Iz*vx), -(veh.a^2*veh.Cf + veh.b^2*veh.Cr)/(veh.Iz*vx)];
    B = [veh.Cf/veh.m; veh.a*veh.Cf/veh.Iz];

    % Analytical step response: x(t) = A^-1 (e^{A t} - I) B delta, t > t_step
    r_th = zeros(size(t_r));
    for k = find(t_r >= lat.t_step)'
        x_k     = A \ ((expm(A*(t_r(k) - lat.t_step)) - eye(2)) * B * lat.delta);
        r_th(k) = x_k(2);
    end

    % Steady state, natural frequency and damping
    r_ss_sim(i) = r(end);
    r_ss_th(i)  = vx * lat.delta / (veh.L + K*vx^2);
    ev          = eig(A);
    wn(i)       = sqrt(real(prod(ev)));
    zeta(i)     = -real(sum(ev)) / (2*wn(i));
    max_err(i)  = max(abs(r - r_th)) / abs(r_ss_th(i)) * 100;

    nexttile;
    plot(t_r, r*180/pi, 'LineWidth', 1.5); hold on;
    plot(t_r, r_th*180/pi, 'k--', 'LineWidth', 1);
    grid on; ylabel('r [deg/s]');
    title(sprintf('v_x = %d km/h   (\\omega_n = %.1f rad/s, \\zeta = %.2f)', ...
                  round(vx*3.6), wn(i), zeta(i)));
    if i == 1, legend('Simulation', 'Analytical', 'Location', 'southeast'); end
end
xlabel('Time [s]');

docs_dir = fullfile(currentProject().RootFolder, 'docs');
exportgraphics(gcf, fullfile(docs_dir, 'level3_step_response.png'), 'Resolution', 150);

%% Results table
fprintf('Understeer gradient K    : %.2f deg/g\n', K*180/pi*env.g);
fprintf('Characteristic speed     : %.0f km/h\n\n', v_ch*3.6);
fprintf('  vx [km/h] | r_ss sim [deg/s] | r_ss th [deg/s] | max error [%%] | wn [rad/s] | zeta\n');
for i = 1:n_v
    fprintf('  %9.0f | %16.3f | %15.3f | %13.3f | %10.1f | %.2f\n', vx_list(i)*3.6, ...
            r_ss_sim(i)*180/pi, r_ss_th(i)*180/pi, max_err(i), wn(i), zeta(i));
end

%% Figure - steady-state yaw-rate gain vs speed
v_ref   = linspace(1, 70, 300);                 % up to ~250 km/h to show v_ch
g_under = v_ref ./ (veh.L + K*v_ref.^2);         % understeer (this car)
g_neut  = v_ref ./ veh.L;                        % neutral steer reference

figure('Name', 'Yaw rate gain');
plot(v_ref*3.6, g_neut, 'k:', 'LineWidth', 1); hold on;
plot(v_ref*3.6, g_under, 'k-', 'LineWidth', 1.2);
plot(vx_list*3.6, r_ss_sim/lat.delta, 'ro', 'MarkerFaceColor', 'r');
xline(v_ch*3.6, '--', sprintf('v_{ch} = %.0f km/h', v_ch*3.6));
grid on; xlabel('Speed [km/h]'); ylabel('Steady-state r/\delta [1/s]');
title(sprintf('Yaw rate gain, understeer gradient %.2f deg/g', K*180/pi*env.g));
legend('Neutral steer (v/L)', 'Analytical, this car', 'Simulation', 'Location', 'northwest');
exportgraphics(gcf, fullfile(docs_dir, 'level3_yaw_gain.png'), 'Resolution', 150);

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
