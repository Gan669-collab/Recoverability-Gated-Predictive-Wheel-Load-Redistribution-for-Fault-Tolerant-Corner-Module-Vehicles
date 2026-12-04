function result = wheel_load_benchmarks()
% Reproduce the prescribed-input benchmarks in Table 2 and Figures 5 and 7.
% Run result = wheel_load_benchmarks from the folder containing this file.
% Inputs follow Table 1 and Equations (3), (4) and (15) of the manuscript.
% The function uses base MATLAB and returns its results without writing files.

dt = 0.010;
tau = 0.0159;
factors = [0.75, 1.00, 1.50, 2.00, 0.90, 1.10];
np = 15;
kt = diag([87000, 87000, 92000, 92000]);
wheelLoad = zeros(np, 4, numel(factors));
frForce = zeros(np, numel(factors));
for index = 1:numel(factors)
    [Ad, Bd] = discretePredictor(tau * factors(index), dt, kt);
    state = zeros(18, 1);
    for step = 1:np
        command = [-1; 1; 1; -1] * 300 * min(step, 5);
        state = Ad * state + Bd * command;
        wheelLoad(step, :, index) = (-kt * state(7:10)).';
        frForce(step, index) = state(16);
    end
end

rows = [1; 5; 10; 15];
time_ms = round(1000 * dt * rows);
frActuator = frForce(rows, 2);
nominalLoad = wheelLoad(rows, 2, 2);
doubleLagLoad = wheelLoad(rows, 2, 4);
sweep = reshape(wheelLoad(rows, 2, 1:4), numel(rows), 4);
ranges = [min(sweep, [], 2), max(sweep, [], 2)];
delta = wheelLoad(rows, :, 5:6) - repmat(wheelLoad(rows, :, 2), [1, 1, 2]);
rmsChange = sqrt(mean(reshape(delta .^ 2, numel(rows), 8), 2));
result.wheel_load = table(time_ms, frActuator, nominalLoad, doubleLagLoad, ...
    ranges(:,1), ranges(:,2), rmsChange, 'VariableNames', ...
    {'time_ms','fr_force_nominal_N','fr_load_nominal_N','fr_load_double_lag_N', ...
     'fr_load_min_N','fr_load_max_N','all_wheel_sensitivity_rms_N'});

time = (0:1100).' * dt;
scheduledX = 55 + 12.5 * time;
delayedX = scheduledX - 12.5 * 0.20;
lateralPosition = lanePath(delayedX);
spatialError = lateralPosition - lanePath(delayedX);
timeError = lateralPosition - lanePath(scheduledX);
result.progression = table(0.20, 2.50, sqrt(mean(spatialError.^2)), ...
    sqrt(mean(timeError.^2)), max(abs(timeError)), 'VariableNames', ...
    {'delay_s','longitudinal_lag_m','spatial_rmse_m','time_indexed_rmse_m','time_indexed_peak_m'});
result.figure5 = table(time, scheduledX, delayedX, lanePath(scheduledX), ...
    lateralPosition, timeError, 'VariableNames', ...
    {'time_s','scheduled_x_m','delayed_x_m','scheduled_y_m','delayed_y_m','time_indexed_error_m'});
end

function [Ad, Bd] = discretePredictor(tau, dt, kt)
% State order: [body position; body velocity; wheel position; wheel velocity; actuator force].
H = [ones(1,4); -[1.080, 1.080, -1.620, -1.620]; [1, -1, 1, -1] * 1.535 / 2];
ks = diag([27358, 27358, 19600, 19600]);
cs = diag([1695, 1695, 1965, 1965]);
mass = diag([1245, 1356, 480]);
gravity = diag([0, 0, 1245 * 9.81 * 0.254]);
A = zeros(18);
B = zeros(18, 4);
A(1:3,4:6) = eye(3);
A(4:6,:) = mass \ [gravity - H*ks*H.', -H*cs*H.', H*ks, H*cs, H];
A(7:10,11:14) = eye(4);
A(11:14,:) = [ks*H.', cs*H.', -kt-ks, -cs, -eye(4)] / 37.5;
A(15:18,15:18) = -eye(4) / tau;
B(15:18,:) = eye(4) / tau;
zoh = expm([A, B; zeros(4,22)] * dt);
Ad = zoh(1:18,1:18);
Bd = zoh(1:18,19:22);
end

function y = lanePath(x)
% Equation (15), including the straight sections before and after the maneuver.
y = zeros(size(x));
idx = x >= 55 & x < 89;
y(idx) = 1.6 * (1 - cos(pi * (x(idx) - 55) / 34));
y(x >= 89 & x < 93) = 3.2;
idx = x >= 93 & x < 134;
y(idx) = 3.2 - 3.15 * (1 - cos(pi * (x(idx) - 93) / 41));
y(x >= 134 & x < 142) = -3.1;
idx = x >= 142 & x < 173;
y(idx) = -3.1 + 1.55 * (1 - cos(pi * (x(idx) - 142) / 31));
end
