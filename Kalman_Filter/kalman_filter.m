
%% TWINRIDE-X - PHASE 3: KALMAN FILTER
clc;
close all;

fprintf('\n===== TWINRIDE-X PHASE 3 =====\n');

%% 1. LOAD SENSOR DATA

load('Sensor_Data/TwinRideX_SensorData.mat');

p = sensorData.configuration;

t = sensorData.time(:);
body_acc = sensorData.body_acc_measured(:);
wheel_acc = sensorData.wheel_acc_measured(:);
suspension = sensorData.suspension_measured(:);

assert(exist('road_ts','var') == 1, ...
    'Load the Phase 1 road_ts variable before running this script.');

road = interp1(road_ts.Time(:), ...
    road_ts.Data(:), t, 'linear', 'extrap');

N = length(t);

%% 2. QUARTER-CAR STATE-SPACE MODEL
p = params;

ms = p.ms;
mu = p.mu;
ks = p.ks;
cs = p.cs;
kt = p.kt;

% State vector:
% x = [zs; zs_dot; zu; zu_dot]

A = [0       1          0             0;
    -ks/ms  -cs/ms      ks/ms         cs/ms;
     0       0          0             1;
     ks/mu   cs/mu     -(ks+kt)/mu   -cs/mu];

B = [0; 0; 0; kt/mu];

% Measurements:
% y = [body acceleration;
%      wheel acceleration;
%      suspension travel]

C = [-ks/ms, -cs/ms, ks/ms, cs/ms;
      ks/mu,  cs/mu, -(ks+kt)/mu, -cs/mu;
      1,      0,    -1,       0];

D = [0; kt/mu; 0];

fprintf('State-space model generated.\n');
fprintf('System states: 4\n');
fprintf('Sensor outputs: 3\n');
fprintf('Observability rank: %d\n', rank(obsv(A,C)));

%% 3. MEASUREMENT VECTOR

Y = [body_acc, wheel_acc, suspension];

%% 4. PROCESS AND MEASUREMENT NOISE

% Process noise covariance intensity
Qc = diag([1e-8, 1e-3, 1e-8, 1e-1]);

% Estimate measurement noise from Phase 2 sensor noise
R = diag([var(sensorData.body_noise(:),1), ...
          var(sensorData.wheel_noise(:),1), ...
          var(sensorData.suspension_noise(:),1)]);

% Prevent zero measurement noise covariance
R = R + diag([1e-8, 1e-8, 1e-10]);

fprintf('\nMeasurement noise covariance:\n');
disp(R);

%% 5. INITIALIZE KALMAN FILTER

x_est = zeros(4,1);

P = diag([0.1, 1, 0.1, 10]);

X_est = zeros(4,N);
Y_est = zeros(N,3);

X_est(:,1) = x_est;

% Initial measurement update
innovation = Y(1,:)' - (C*x_est + D*road(1));

K = P*C'/(C*P*C' + R);

x_est = x_est + K*innovation;

P = (eye(4)-K*C)*P*(eye(4)-K*C)' + K*R*K';

X_est(:,1) = x_est;

%% 6. KALMAN FILTER LOOP

I = eye(4);

for k = 2:N

    dtk = t(k)-t(k-1);

    % Exact variable-step discretization
    augmented = [A B; zeros(1,5)];

    F = expm(augmented*dtk);

    Ad = F(1:4,1:4);
    Bd = F(1:4,5);

    % Process covariance
    Qd = Qc*dtk;

    % Prediction
    x_pred = Ad*x_est + Bd*road(k-1);

    P_pred = Ad*P*Ad' + Qd;

    % Measurement update
    y_pred = C*x_pred + D*road(k);

    innovation = Y(k,:)' - y_pred;

    S = C*P_pred*C' + R;

    K = P_pred*C'/S;

    x_est = x_pred + K*innovation;

    % Joseph covariance update
    P = (I-K*C)*P_pred*(I-K*C)' + K*R*K';

    % Store results
    X_est(:,k) = x_est;

end

%% 7. ESTIMATED SENSOR OUTPUTS

for k = 1:N
    Y_est(k,:) = (C*X_est(:,k) + D*road(k))';
end

%% 8. ESTIMATION ERROR

residual = Y - Y_est;

RMSE = sqrt(mean(residual.^2,1));

fprintf('\n===== KALMAN FILTER RESULTS =====\n');

fprintf('Body acceleration RMSE: %.6f m/s^2\n',RMSE(1));
fprintf('Wheel acceleration RMSE: %.6f m/s^2\n',RMSE(2));
fprintf('Suspension travel RMSE: %.8f m\n',RMSE(3));

%% 9. STATE ESTIMATION PLOTS

figure('Name','TwinRide-X Kalman State Estimation');

subplot(2,2,1);
plot(t,X_est(1,:),'b','LineWidth',1.3);
grid on;
title('Estimated Body Displacement');
xlabel('Time (s)');
ylabel('Displacement (m)');

subplot(2,2,2);
plot(t,X_est(2,:),'r','LineWidth',1.3);
grid on;
title('Estimated Body Velocity');
xlabel('Time (s)');
ylabel('Velocity (m/s)');

subplot(2,2,3);
plot(t,X_est(3,:),'b','LineWidth',1.3);
grid on;
title('Estimated Wheel Displacement');
xlabel('Time (s)');
ylabel('Displacement (m)');

subplot(2,2,4);
plot(t,X_est(4,:),'r','LineWidth',1.3);
grid on;
title('Estimated Wheel Velocity');
xlabel('Time (s)');
ylabel('Velocity (m/s)');

sgtitle('TwinRide-X: Kalman Filter State Estimation');

%% 10. SENSOR MEASUREMENT COMPARISON

figure('Name','TwinRide-X Sensor Estimation');

sensor_names = {'Body Acceleration', ...
                'Wheel Acceleration', ...
                'Suspension Travel'};

for k = 1:3
    subplot(3,1,k);
    plot(t,Y(:,k),'b','LineWidth',1);
    hold on;
    plot(t,Y_est(:,k),'r--','LineWidth',1.2);
    grid on;
    title(sensor_names{k});
    xlabel('Time (s)');
    legend('Measured','Kalman Estimated');
end

sgtitle('Measured vs Kalman Estimated Sensor Outputs');

%% 11. SAVE PHASE 3 RESULTS

results.time = t;
results.estimated_states = X_est;
results.estimated_outputs = Y_est;
results.measured_outputs = Y;
results.residual = residual;
results.RMSE = RMSE;
results.A = A;
results.B = B;
results.C = C;
results.D = D;
results.R = R;
results.Qc = Qc;

if ~exist('Results','dir')
    mkdir('Results');
end

save('Results/TwinRideX_KalmanResults.mat', ...
    'results');

fprintf('\nResults saved successfully.\n');
fprintf('File: Results/TwinRideX_KalmanResults.mat\n');

fprintf('\n===== PHASE 3 KALMAN FILTER COMPLETED =====\n');
