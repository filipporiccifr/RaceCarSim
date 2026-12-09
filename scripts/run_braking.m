%% run_braking.m - Level 2: full braking from 100 km/h to standstill
% Scenario: full throttle up to drv.v_brake, then threshold braking with a
% fixed brake bias until the car stops. Computes the braking KPIs and
% compares the braking distance with the analytical lower bound given by an
% ideal brake distribution (both axles at their grip limit at all times).

clear; clc; close all;

params_base;                                    % load env, veh, pt, brk, drv, sim_cfg
out  = sim('RaceCar', 'StopTime', num2str(sim_cfg.t_stop));
logs = out.logsout;

[t_v,  v    ] = getSignal(logs, 'v');           % [m/s]
[t_x,  x    ] = getSignal(logs, 'x');           % [m]
[t_a,  a    ] = getSignal(logs, 'a');           % [m/s^2]
[t_b,  brake] = getSignal(logs, 'brake');       % [-]
[t_ff, Fz_f ] = getSignal(logs, 'Fz_f');        % [N]
[t_fr, Fz_r ] = getSignal(logs, 'Fz_r');        % [N]
[t_l,  lim  ] = getSignal(logs, 'lim_axle');    % [-] 0 system, 1 front, 2 rear

%% Braking phase
t_b0  = t_b(find(brake > 0.5, 1));              % [s] braking starts
t_end = t_v(end);                               % [s] car stopped
v0    = interp1(t_v, v, t_b0);                  % [m/s] speed at brake start
x0    = interp1(t_x, x, t_b0);                  % [m]   position at brake start

d_brake = x(end) - x0;                          % [m] braking distance
T_brake = t_end - t_b0;                         % [s] braking time
in_brk  = t_a >= t_b0;
d_peak  = max(-a(in_brk)) / env.g;              % [g] peak deceleration

lim_brk  = lim(t_l >= t_b0);
share_f  = 100 * mean(lim_brk == 1);            % [%] time limited by front axle
share_r  = 100 * mean(lim_brk == 2);            % [%] time limited by rear axle

%% Analytical lower bound: ideal brake distribution
% With an ideal (variable) bias both axles reach the grip limit together,
% so the deceleration depends only on the total vertical load:
%   m*d = mu*(m*g + D(v)) + F_res(v)
v_ref   = linspace(drv.v_stop, v0, 20000);
D_ref   = 0.5*env.rho*veh.ClA*v_ref.^2;
Fres    = 0.5*env.rho*veh.CdA*v_ref.^2 + veh.Crr*veh.m*env.g;
d_ideal = (veh.mu*(veh.m*env.g + D_ref) + Fres) / veh.m;     % [m/s^2]
x_ideal = trapz(v_ref, v_ref ./ d_ideal);                    % [m]

fprintf('Brake bias (front)       : %6.0f %%\n', 100*brk.bias_f);
fprintf('Speed at brake start     : %6.1f km/h\n', v0*3.6);
fprintf('Braking distance         : %6.2f m\n', d_brake);
fprintf('Ideal-bias lower bound   : %6.2f m (+%.1f %%)\n', x_ideal, 100*(d_brake/x_ideal - 1));
fprintf('Braking time             : %6.2f s\n', T_brake);
fprintf('Peak deceleration        : %6.2f g\n', d_peak);
fprintf('Limited by front / rear  : %5.0f %% / %.0f %% of braking time\n', share_f, share_r);

%% Figure - braking manoeuvre
figure('Name', 'Braking from 100 km/h');

subplot(3,1,1);
plot(t_v - t_b0, v*3.6, 'LineWidth', 1.5);
xlim([0 T_brake]); grid on; ylabel('Speed [km/h]');
title(sprintf('Braking from %.0f km/h, bias %.0f %% front: %.1f m', v0*3.6, 100*brk.bias_f, d_brake));

subplot(3,1,2);
plot(t_a - t_b0, -a/env.g, 'LineWidth', 1.5);
xlim([0 T_brake]); grid on; ylabel('Deceleration [g]');

subplot(3,1,3);
plot(t_ff - t_b0, Fz_f, 'LineWidth', 1.5); hold on;
plot(t_fr - t_b0, Fz_r, 'LineWidth', 1.5);
xlim([0 T_brake]); grid on; xlabel('Time from brake start [s]'); ylabel('Axle load [N]');
legend('Front', 'Rear', 'Location', 'east');

docs_dir = fullfile(currentProject().RootFolder, 'docs');
exportgraphics(gcf, fullfile(docs_dir, 'level2_braking.png'), 'Resolution', 150);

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
