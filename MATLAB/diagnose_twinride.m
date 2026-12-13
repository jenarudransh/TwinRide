
%% TWINRIDE-X: SIMULINK SIGNAL DIAGNOSTICS

ts = simOut.get('simulink_outputs');

t_sim = ts.Time;
Y = squeeze(ts.Data);

fprintf('\n===== SIMULINK CHANNEL DIAGNOSTICS =====\n');

for k = 1:size(Y,2)

    fprintf('\nChannel %d\n',k);
    fprintf('Minimum: %.6f\n',min(Y(:,k)));
    fprintf('Maximum: %.6f\n',max(Y(:,k)));
    fprintf('RMS: %.6f\n',sqrt(mean(Y(:,k).^2)));

end

fprintf('\n===== MATLAB REFERENCE DIAGNOSTICS =====\n');

refs = {
    'Road displacement',zr
    'Body displacement',zs
    'Wheel displacement',zu
    'Body acceleration',bodyAcceleration
    'Wheel acceleration',wheelAcceleration
    'Suspension travel',suspensionTravel
    };

for k = 1:size(refs,1)

    v = refs{k,2};

    fprintf('\n%s\n',refs{k,1});
    fprintf('Minimum: %.6f\n',min(v));
    fprintf('Maximum: %.6f\n',max(v));
    fprintf('RMS: %.6f\n',sqrt(mean(v.^2)));

end

% Check the road input used by Simulink
roadInput = interp1(road_ts.Time, ...
    squeeze(road_ts.Data),t_sim);

fprintf('\n===== ROAD INPUT VALIDATION =====\n');

fprintf('Road input RMSE: %.10e\n', ...
    sqrt(mean((interp1(tSol,zr,t_sim)-roadInput).^2)));

