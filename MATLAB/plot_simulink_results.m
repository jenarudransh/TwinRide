
%% TWINRIDE-X: SIX-CHANNEL SIMULINK VISUALIZATION

% Retrieve simulation results
ts = simOut.get('simulink_outputs');

t = ts.Time;
Y = squeeze(ts.Data);

% Expected Mux order:
% 1 Road displacement
% 2 Body displacement
% 3 Wheel displacement
% 4 Body acceleration
% 5 Wheel acceleration
% 6 Suspension travel

figure('Name','TwinRide-X Simulink Results', ...
    'Color','w','Position',[100 100 1200 800]);

tiledlayout(3,2,'TileSpacing','compact');

signalNames = {
    'Road Displacement'
    'Body Displacement'
    'Wheel Displacement'
    'Body Acceleration'
    'Wheel Acceleration'
    'Suspension Travel'
    };

signalUnits = {
    'm'
    'm'
    'm'
    'm/s^2'
    'm/s^2'
    'm'
    };

for k = 1:6

    nexttile;

    plot(t,Y(:,k),'LineWidth',1.4);

    grid on;
    title(signalNames{k});
    xlabel('Time (s)');
    ylabel(signalUnits{k});

end

sgtitle('TWINRIDE-X: Six-Channel Simulink Response');

