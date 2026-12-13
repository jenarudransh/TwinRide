
function zr = road_profile(t, roadType, params)
% TWINRIDE-X ROAD PROFILE GENERATOR
%
% Input:
% t        - Time vector (s)
% roadType - smooth / sinusoidal / bump / pothole
% params   - Vehicle parameters
%
% Output:
% zr       - Road displacement (m)

zr = zeros(size(t));

switch lower(roadType)

    case 'smooth'
        % Ideal smooth road
        zr = zeros(size(t));

    case 'sinusoidal'
        % Continuous undulating road
        amplitude = 0.01;   % 10 mm
        frequency = 2;      % 2 Hz

        zr = amplitude * sin(2*pi*frequency*t);

    case 'bump'
        % Half-cosine speed bump
        height = 0.05;       % 50 mm
        length = 1.5;        % 1.5 metres
        speed = 5;           % 5 m/s

        startPosition = 5;   % Road bump starts at 5 m

        position = speed*t;
        x = position - startPosition;

        duration = length/speed;

        idx = (x >= 0) & (x <= length);

        zr(idx) = (height/2) .* ...
            (1 - cos(2*pi*x(idx)/length));

    case 'pothole'
        % Negative half-cosine road depression
        depth = 0.04;        % 40 mm
        length = 1.0;        % 1 metre
        speed = 5;           % 5 m/s

        startPosition = 5;

        position = speed*t;
        x = position - startPosition;

        idx = (x >= 0) & (x <= length);

        zr(idx) = -(depth/2) .* ...
            (1 - cos(2*pi*x(idx)/length));

    otherwise
        error('Unknown road profile selected.');

end

end
