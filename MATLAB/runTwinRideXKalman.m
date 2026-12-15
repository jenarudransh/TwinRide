
function results = runTwinRideXKalman(rootDir, road_ts)

% TWINRIDE-X KALMAN FILTER
% App-compatible version of the existing Kalman implementation.

fprintf('\n===== TWINRIDE-X KALMAN FILTER =====\n');

%% 1. LOAD SENSOR DATA

sensorFile = fullfile(rootDir, 'Sensor_Model', ...
    'Sensor_Data', 'TwinRideX_SensorData.mat');

if ~isfile(sensorFile)
    error('Sensor data file not found: %s', sensorFile);
end

S = load(sensorFile);

if ~isfield(S,'sensorData')
    error('sensorData variable not found in sensor MAT file.');
end

sensorData = S.sensorData;

t = sensorData.time(:);
body_acc = sensorData.body_acc_measured(:);
wheel_acc = sensorData.wheel_acc_measured(:);
suspension = sensorData.suspension_measured(:);

if isempty(road_ts)
    error('Road input timeseries is empty.');
end

road = interp1(road_ts.Time(:), ...
    squeeze(road_ts.Data(:)), t, 'linear', 'extrap');

N = length(t);

if any([numel(body_acc),numel(wheel_acc), ...
        numel(suspension)] ~= N)
    error('Sensor signal lengths do not match the time vector.');
end

%% 2. LOAD VEHICLE PARAMETERS FROM SIMULINK WORKSPACE

p.ms = evalin('base','ms');
p.mu = evalin('base','mu');
p.ks = evalin('base','ks');
p.cs = evalin('base','cs');
p.kt = evalin('base','kt');

ms = p.ms;
mu = p.mu;
ks = p.ks;
cs = p.cs;
kt = p.kt;

%% 3. QUARTER-CAR STATE-SPACE MODEL

A = [0       1          0             0;
    -ks/ms  -cs/ms      ks/ms         cs/ms;
     0       0          0             1;
     ks/mu   cs/mu     -(ks+kt)/mu   -cs/mu];

B = [0; 0; 0; kt/mu];

C = [-ks/ms, -cs/ms, ks/ms, cs/ms;
      ks/mu,  cs/mu, -(ks+kt)/mu, -cs/mu;
      1,      0,    -1,       0];

D = [0; kt/mu; 0];

fprintf('Observability rank: %d\n',rank(obsv(A,C)));

%% 4. MEASUREMENTS AND NOISE

Y = [body_acc, wheel_acc, suspension];

Qc = diag([1e-8, 1e-3, 1e-8, 1e-1]);

R = diag([var(sensorData.body_noise(:),1), ...
          var(sensorData.wheel_noise(:),1), ...
          var(sensorData.suspension_noise(:),1)]);

R = R + diag([1e-8, 1e-8, 1e-10]);

%% 5. INITIALIZE FILTER

x_est = zeros(4,1);
P = diag([0.1, 1, 0.1, 10]);

X_est = zeros(4,N);
Y_est = zeros(N,3);

I = eye(4);

% Initial measurement update
innovation = Y(1,:)' - (C*x_est + D*road(1));

K = P*C'/(C*P*C' + R);

x_est = x_est + K*innovation;

P = (I-K*C)*P*(I-K*C)' + K*R*K';

X_est(:,1) = x_est;

%% 6. KALMAN FILTER LOOP

for k = 2:N

    dtk = t(k)-t(k-1);

    augmented = [A B; zeros(1,5)];

    F = expm(augmented*dtk);

    Ad = F(1:4,1:4);
    Bd = F(1:4,5);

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

    P = (I-K*C)*P_pred*(I-K*C)' + K*R*K';

    X_est(:,k) = x_est;

end

%% 7. ESTIMATED SENSOR OUTPUTS

for k = 1:N
    Y_est(k,:) = (C*X_est(:,k) + D*road(k))';
end

%% 8. ESTIMATION ERRORS

residual = Y-Y_est;

RMSE = sqrt(mean(residual.^2,1));

fprintf('\nBody acceleration RMSE: %.6f\n',RMSE(1));
fprintf('Wheel acceleration RMSE: %.6f\n',RMSE(2));
fprintf('Suspension response RMSE: %.8f\n',RMSE(3));

%% 9. SAVE RESULTS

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

resultFolder = fullfile(rootDir,'Results');

if ~isfolder(resultFolder)
    mkdir(resultFolder);
end

save(fullfile(resultFolder, ...
    'TwinRideX_KalmanResults.mat'),'results');

fprintf('\nKalman filter completed successfully.\n');

end
