function out = simulateScan(p, model, options)
%SIMULATESCAN One accelerate, expose and brake pass of the chuck in all six directions.
%   model comes from stage.chuck.build. Motion is relative to the moving setpoint, so the rigid stage at
%   its setpoint reads zero. The feedforward knows the nominal mass and center of mass, and the simulated
%   chuck has the offsets in p.six. options.learned (six wanted forces per sample, or []) is added to the
%   feedforward. options.noise turns on sensor noise and floor vibration, with options.seed.
%   out.error_m is the error of the point under the lens in x, y and z, and out.motion the six directions
%   as the controller measures them.
T = model.sys.period;
samples = model.samples;
g = model.geometry;
nominal = p.chuck.mass_kg;
actual = nominal * (1 + p.six.massError);
% In the moving frame the setpoint's acceleration acts as a force at the actual center of mass. Each
% sample holds the acceleration at its middle, so holding it adds no delay.
acceleration = model.middleAcceleration;
offset = p.six.centerOffset_m;
inertial = zeros(6, samples);
inertial(1, :) = -actual * acceleration';
inertial(5, :) = -actual * offset(3) * acceleration';
inertial(6, :) = actual * offset(2) * acceleration';
if options.noise
    randn('state', options.seed); %#ok<RAND>
    noise = p.six.sensorNoise_m * randn(8, samples);
    inertial(1:3, :) = inertial(1:3, :) - actual * stage.chuck.frameAcceleration(p, samples, T);
else
    noise = zeros(8, samples);
end
wanted = zeros(6, samples);
wanted(1, :) = nominal * model.ahead.acceleration';
if ~isempty(options.learned)
    wanted = wanted + options.learned;
end
[Ac, Bc, Cc, Dc] = stage.chuck.controllerSystem(model.sections);
S = g.toMotion * model.sys.C;
readNoise = g.toMotion * noise;
x = zeros(size(model.sys.A, 1), 1);
xc = zeros(size(Ac, 1), 1);
delay = p.control.delaySamples;
buffer = zeros(6, delay);
out.motion = zeros(6, samples);
state = zeros(numel(model.sys.motion), samples);
force = zeros(8, samples);
for k = 1:samples
    state(:, k) = x(model.sys.motion);
    measured = S * x + readNoise(:, k);
    out.motion(:, k) = measured;
    command = wanted(:, k) - Dc * measured + Cc * xc;
    xc = Ac * xc - Bc * measured;
    applied = command;
    if delay > 0
        applied = buffer(:, end);
        buffer = [command, buffer(:, 1:end - 1)];
    end
    force(:, k) = g.allocation * applied;
    x = model.sys.A * x + model.sys.B * force(:, k) + model.sys.G * model.carrier(:, k) + model.disturb * inertial(:, k);
end
out.time_s = model.time_s;
out.force_N = force;
% The point under the lens moves across the chuck as it scans, at the height of the wafer.
point = [-(model.setpoint.position' - model.middle); zeros(1, samples)];
height = p.six.surfaceHeight_m;
bending = zeros(1, samples);
if any(state(7:end, end))
    grid = linspace(min(point(1, :)), max(point(1, :)), 41);
    shapes = model.plate.shape(grid, zeros(size(grid)));
    bending = sum(interp1(grid, shapes, point(1, :)')' .* state(7:end, :), 1);
end
out.error_m = [state(1, :) + height * state(5, :); state(2, :) - height * state(4, :) + point(1, :) .* state(6, :); state(3, :) - point(1, :) .* state(5, :) + bending];
out.centerError_m = state(1:3, :);
end
