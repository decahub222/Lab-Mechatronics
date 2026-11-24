%% Carriage 1 - measured step response (PID)
% Loads a test saved after the run and plots the position x1 [m]
% logged by the To Workspace block after gain K.
clear; close all; clc

fileName = 'PID_C1_S1_r1.mat';   % file saved after the test

%% Load the signal
D = load(fileName);
if isfield(D, 'out')
    sig  = D.out.simout;
    tout = D.out.tout;
elseif isfield(D, 'simout')
    sig  = D.simout;
    tout = [];
else
    error('%s: no variable "out" or "simout" found', fileName);
end

% Works with Timeseries, Structure With Time or Array format
if isa(sig, 'timeseries')
    t = sig.Time;  x = squeeze(sig.Data);
elseif isstruct(sig)
    t = sig.time;  x = sig.signals.values;
else
    t = tout;      x = sig;
end
t = double(t(:));  x = double(x(:));

%% Reference (same values as the Step block)
tStep = 0.1;    % [s] step time
xRef  = 0.01;   % [m] step amplitude
r = xRef * (t >= tStep);

%% Performance indices
sel = t >= tStep;
x0  = mean(x(~sel));                              % position before the step
S   = stepinfo(x(sel), t(sel) - tStep, xRef, x0, 'SettlingTimeThreshold', 0.02);
eSS = xRef - mean(x(t >= t(end) - 0.5));          % mean error over the last 0.5 s

fprintf('File               : %s\n', fileName);
fprintf('Overshoot          : %.1f %%\n', S.Overshoot);
fprintf('Rise time (10-90%%) : %.3f s\n', S.RiseTime);
fprintf('Settling time (2%%) : %.3f s\n', S.SettlingTime);
fprintf('Steady-state error : %.3f mm\n', eSS*1e3);

%% Plot
figure('Name', 'Step response - carriage 1');
plot(t, x*1e3, 'b', 'LineWidth', 1.5); hold on;
stairs(t, r*1e3, 'r--', 'LineWidth', 1.2);
yline(xRef*1e3*[0.98 1.02], 'k:');                % +-2 % band
grid on;
xlabel('$t$ [s]', 'Interpreter', 'latex');
ylabel('$x_1$ [mm]', 'Interpreter', 'latex');
legend('measured $x_1$', 'reference', '$\pm 2\,\%$ band', ...
       'Interpreter', 'latex', 'Location', 'southeast');
title('PID - step response of carriage 1 (10 mm)');
set(gca, 'FontSize', 14, 'TickLabelInterpreter', 'latex');