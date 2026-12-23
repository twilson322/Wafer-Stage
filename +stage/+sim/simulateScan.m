function out = simulateScan(p, options)
%SIMULATESCAN One accelerate, expose and brake pass of the stage under its digital controllers.
%   The stage is integrated with fixed-step RK4, with each amplifier's voltage limited. The controllers run
%   at control.rate_Hz and their current commands reach the amplifiers delaySamples samples later. The
%   carrier follows the chuck, never the setpoint, with feedforward for the force it has to pass on.
%   options fields: massFactor and snapFactor scale the two feedforward terms, couplingFactor scales the
%   cancellation of the coupling's spring force, noise adds sensor noise,
%   and injection (struct with frequency_Hz and amplitude_A, or []) replaces the scan by a sine on the
%   chuck's current while both loops hold position.
c = stage.control.controllerDesign(p);
plant = stage.model.plantMatrices(p);
h = p.sim.step_s;
T = c.period;
steps = round(T / h);
standing = ~isempty(options.injection);
if standing
    duration = 0.4;
else
    times = stage.model.setpointTimes(p);
    duration = times.finish + 0.02;
end
samples = round(duration / T);
sampleTime = (0:samples - 1).' * T;
if standing
    still = zeros(samples, 1);
    r = struct('position', still);
    ahead = struct('acceleration', still, 'snap', still);
    injected = options.injection.amplitude_A * sin(2 * pi * options.injection.frequency_Hz * sampleTime);
else
    r = stage.model.setpoint(sampleTime, p);
    ahead = stage.model.setpoint(sampleTime + c.feedforwardLead, p);
    injected = zeros(samples, 1);
end
noise = zeros(samples, 1);
if options.noise
    noise = p.sensor.noise_m * gaussianSequence(p.sim.seed, samples);
end
chuckForce = options.massFactor * c.massFeedforward * ahead.acceleration + options.snapFactor * c.snapFeedforward * ahead.snap;
couplingGain = options.couplingFactor * p.control.couplingCancelled * p.coupling.stiffness_Npm;
carrierForce = (p.carrier.mass_kg + p.chuck.mass_kg) * ahead.acceleration;

wc = 2 * pi * p.currentLoop.bandwidth_Hz;
Kp = wc * [p.lorentz.inductance_H; p.motor.inductance_H];
Ki = wc * [p.lorentz.resistance_ohm; p.motor.resistance_ohm];
limit = [p.lorentz.maxVoltage_V; p.motor.maxVoltage_V];
A = plant.A;
B = plant.B(:, 1:2);
G = plant.B(:, 3);
waveNumber = 2 * pi / p.cogging.pitch_m;

x = zeros(8, 1);
z = zeros(2, 1);
chuckMemory = zeros(size(c.chuck, 1), 2);
carrierMemory = zeros(size(c.carrier, 1), 2);
buffer = zeros(2, max(c.delaySamples, 1));
out.time_s = sampleTime;
out.error_m = zeros(samples, 1);
out.offset_m = zeros(samples, 1);
out.current_A = zeros(samples, 2);
out.command_A = zeros(samples, 1);
out.measured_m = zeros(samples, 1);
out.peakVoltage_V = zeros(1, 2);
out.saturated = false;
for k = 1:samples
    position = plant.C * x;
    out.error_m(k) = r.position(k) - position;
    out.offset_m(k) = x(1) - x(6);
    out.current_A(k, :) = x([5, 8]);
    out.measured_m(k) = position;
    [chuckFeedback, chuckMemory] = runSections(c.chuck, chuckMemory, r.position(k) - position - noise(k));
    [carrierFeedback, carrierMemory] = runSections(c.carrier, carrierMemory, x(1) - x(6));
    command = [(chuckFeedback + chuckForce(k) + couplingGain * (x(1) - x(6))) / p.lorentz.forceConstant_NpA; (carrierFeedback + carrierForce(k)) / p.motor.forceConstant_NpA];
    out.command_A(k) = command(1);
    command(1) = command(1) + injected(k);
    if c.delaySamples == 0
        reference = command;
    else
        reference = buffer(:, end);
        buffer = [command, buffer(:, 1:end - 1)];
    end
    for j = 1:steps
        [k1, q1, v] = rate(x, z);
        [k2, q2] = rate(x + h / 2 * k1, z + h / 2 * q1);
        [k3, q3] = rate(x + h / 2 * k2, z + h / 2 * q2);
        [k4, q4] = rate(x + h * k3, z + h * q3);
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
        z = z + h / 6 * (q1 + 2 * q2 + 2 * q3 + q4);
        out.peakVoltage_V = max(out.peakVoltage_V, abs(v.'));
    end
end
out.saturated = any(out.peakVoltage_V >= limit.' - 1e-9);

    function [dx, dz, voltage] = rate(state, integral)
        difference = reference - state([5, 8]);
        voltage = min(max(Kp .* difference + Ki .* integral, -limit), limit);
        disturbance = -p.cable.drag_N * tanh(state(7) / 1e-3) + p.cogging.amplitude_N * sin(waveNumber * state(6));
        dx = A * state + B * voltage + G * disturbance;
        dz = difference;
    end
end

function [value, memory] = runSections(sections, memory, value)
for n = 1:size(sections, 1)
    b = sections(n, :);
    input = value;
    value = b(1) * input + memory(n, 1);
    memory(n, 1) = b(2) * input - b(4) * value + memory(n, 2);
    memory(n, 2) = b(3) * input - b(5) * value;
end
end

function values = gaussianSequence(seed, count)
% Park-Miller generator with Box-Muller, so runs repeat exactly everywhere.
values = zeros(count, 1);
state = mod(seed, 2147483646) + 1;
for n = 1:count
    state = mod(16807 * state, 2147483647);
    first = state / 2147483647;
    state = mod(16807 * state, 2147483647);
    values(n) = sqrt(-2 * log(first)) * cos(2 * pi * state / 2147483647);
end
end
