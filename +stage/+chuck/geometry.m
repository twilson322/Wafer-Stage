function layout = geometry(parameters, plate)
%GEOMETRY How the chuck's eight actuators and eight sensors act on its motion. Motion is [x; y; z;
%   Rx; Ry; Rz] of the center of mass (small angles), then the bending modes. x is the scan
%   direction and z points up. layout.actuation maps actuator forces to generalized forces,
%   layout.sensing maps motion to sensor readings, and layout.massMatrix is diagonal. Actuators 1 to
%   4 push up near the corners and 5 to 8 push sideways: two along x and two along y.
%   layout.allocation gives the smallest actuator forces for six wanted forces and torques. By the
%   plate's symmetry those do not push on the first two bending modes.
six = parameters.six;
mass = parameters.chuck.mass_kg;
modes = six.modes;
corner = [1, 1; -1, 1; -1, -1; 1, -1];
layout.vertical = six.verticalActuator_m * corner;
horizontalActuator = six.horizontalActuator_m;
layout.horizontal = [0, horizontalActuator;
    0, -horizontalActuator;
    horizontalActuator, 0;
    -horizontalActuator, 0];
direction = [1, 0; 1, 0; 0, 1; 0, 1];
drop = -six.horizontalDrop_m;
W = zeros(6 + modes, 8);
for motorIndex = 1:4
    W(1:6, motorIndex) = wrench([layout.vertical(motorIndex, :), 0], [0, 0, 1]);
    W(1:6, 4 + motorIndex) = wrench([layout.horizontal(motorIndex, :), drop], ...
        [direction(motorIndex, :), 0]);
end
W(7:end, 1:4) = plate.shape(layout.vertical(:, 1), layout.vertical(:, 2))';
layout.actuation = W;
layout.sensor = six.sensor_m * corner;
S = zeros(8, 6 + modes);
for motorIndex = 1:4
    sensor = layout.sensor(motorIndex, 1);
    sensorParameters = layout.sensor(motorIndex, 2);
    S(motorIndex, 1:6) = [0, 0, 1, sensorParameters, -sensor, 0];
    % Two corners read x and two read y, at the height of the center of mass.
    if mod(motorIndex, 2) == 1
        S(4 + motorIndex, 1:6) = [1, 0, 0, 0, 0, -sensorParameters];
    else
        S(4 + motorIndex, 1:6) = [0, 1, 0, 0, 0, sensor];
    end
end
S(1:4, 7:end) = plate.shape(layout.sensor(:, 1), layout.sensor(:, 2));
layout.sensing = S;
side = six.side_m;
tilt = mass * (side^2 + six.thickness_m^2) / 12;
layout.inertia = [mass, mass, mass, tilt, tilt, mass * side^2 / 6];
layout.massMatrix = diag([layout.inertia, ones(1, modes)]);
layout.toMotion = pinv(S(:, 1:6));
layout.allocation = pinv(W(1:6, :));
end

function vector = wrench(position, force)
vector = [force, cross(position, force)]';
end
