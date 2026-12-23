function g = geometry(p, plate)
%GEOMETRY How the chuck's eight actuators and eight sensors act on its motion.
%   Motion is [x; y; z; Rx; Ry; Rz] of the center of mass (small angles), then the bending modes. x is the
%   scan direction and z points up. g.actuation maps actuator forces to generalized forces, g.sensing maps
%   motion to sensor readings, and g.massMatrix is diagonal. Actuators 1 to 4 push up near the corners and
%   5 to 8 push sideways: two along x and two along y.
%   g.allocation gives the smallest actuator forces for six wanted forces and torques. By the plate's
%   symmetry those do not push on the first two bending modes.
c = p.six;
m = p.chuck.mass_kg;
modes = c.modes;
corner = [1, 1; -1, 1; -1, -1; 1, -1];
g.vertical = c.verticalActuator_m * corner;
a = c.horizontalActuator_m;
g.horizontal = [0, a; 0, -a; a, 0; -a, 0];
direction = [1, 0; 1, 0; 0, 1; 0, 1];
drop = -c.horizontalDrop_m;
W = zeros(6 + modes, 8);
for k = 1:4
    W(1:6, k) = wrench([g.vertical(k, :), 0], [0, 0, 1]);
    W(1:6, 4 + k) = wrench([g.horizontal(k, :), drop], [direction(k, :), 0]);
end
W(7:end, 1:4) = plate.shape(g.vertical(:, 1), g.vertical(:, 2))';
g.actuation = W;
g.sensor = c.sensor_m * corner;
S = zeros(8, 6 + modes);
for k = 1:4
    x = g.sensor(k, 1);
    y = g.sensor(k, 2);
    S(k, 1:6) = [0, 0, 1, y, -x, 0];
    % Two corners read x and two read y, at the height of the center of mass.
    if mod(k, 2) == 1
        S(4 + k, 1:6) = [1, 0, 0, 0, 0, -y];
    else
        S(4 + k, 1:6) = [0, 1, 0, 0, 0, x];
    end
end
S(1:4, 7:end) = plate.shape(g.sensor(:, 1), g.sensor(:, 2));
g.sensing = S;
side = c.side_m;
tilt = m * (side^2 + c.thickness_m^2) / 12;
g.inertia = [m, m, m, tilt, tilt, m * side^2 / 6];
g.massMatrix = diag([g.inertia, ones(1, modes)]);
g.toMotion = pinv(S(:, 1:6));
g.allocation = pinv(W(1:6, :));
end

function w = wrench(position, force)
w = [force, cross(position, force)]';
end
