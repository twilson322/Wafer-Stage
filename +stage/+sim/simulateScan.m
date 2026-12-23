function out = simulateScan(parameters, options)
%SIMULATESCAN One accelerate, expose and brake pass of the stage under its digital controllers. The
%   stage is integrated with fixed-step RK4, with each amplifier's voltage limited. The controllers
%   run at control.rate_Hz and their current commands reach the amplifiers delaySamples samples
%   later. The carrier follows the chuck, never the setpoint, with feedforward for the force it has
%   to pass on. options fields: massFactor and snapFactor scale the two feedforward terms,
%   couplingFactor scales the cancellation of the coupling's spring force, noise adds sensor noise,
%   and injection (struct with frequency_Hz and amplitude_A, or []) replaces the scan by a sine on
%   the chuck's current while both loops hold position.
controller = stage.control.controllerDesign(parameters);
plant = stage.model.plantMatrices(parameters);
step = parameters.sim.step_s;
period = controller.period;
steps = round(period / step);
standing = ~isempty(options.injection);
if standing
    duration = 0.4;
else
    times = stage.model.setpointTimes(parameters);
    duration = times.finish + 0.02;
end
samples = round(duration / period);
sampleTime = (0:samples - 1).' * period;
if standing
    still = zeros(samples, 1);
    target = struct('position', still);
    ahead = struct('acceleration', still, 'snap', still);
    injected = options.injection.amplitude_A * ...
        sin(2 * pi * options.injection.frequency_Hz * sampleTime);
else
    target = stage.model.setpoint(sampleTime, parameters);
    ahead = stage.model.setpoint(sampleTime + controller.feedforwardLead, parameters);
    injected = zeros(samples, 1);
end
noise = zeros(samples, 1);
if options.noise
    noise = parameters.sensor.noise_m * gaussianSequence(parameters.sim.seed, samples);
end
chuckForce = options.massFactor * controller.massFeedforward * ahead.acceleration + ...
    options.snapFactor * controller.snapFeedforward * ahead.snap;
couplingGain = options.couplingFactor * parameters.control.couplingCancelled * ...
    parameters.coupling.stiffness_Npm;
carrierForce = (parameters.carrier.mass_kg + parameters.chuck.mass_kg) * ahead.acceleration;

crossover_radps = 2 * pi * parameters.currentLoop.bandwidth_Hz;
Kp = crossover_radps * [parameters.lorentz.inductance_H; parameters.motor.inductance_H];
Ki = crossover_radps * [parameters.lorentz.resistance_ohm; parameters.motor.resistance_ohm];
limit = [parameters.lorentz.maxVoltage_V; parameters.motor.maxVoltage_V];
A = plant.A;
B = plant.B(:, 1:2);
G = plant.B(:, 3);
waveNumber = 2 * pi / parameters.cogging.pitch_m;

x = zeros(8, 1);
z = zeros(2, 1);
chuckMemory = zeros(size(controller.chuck, 1), 2);
carrierMemory = zeros(size(controller.carrier, 1), 2);
buffer = zeros(2, max(controller.delaySamples, 1));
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
    out.error_m(k) = target.position(k) - position;
    out.offset_m(k) = x(1) - x(6);
    out.current_A(k, :) = x([5, 8]);
    out.measured_m(k) = position;
    [chuckFeedback, chuckMemory] = runSections(controller.chuck, chuckMemory, ...
        target.position(k) - position - noise(k));
    [carrierFeedback, carrierMemory] = runSections(controller.carrier, carrierMemory, x(1) - x(6));
    command = [(chuckFeedback + chuckForce(k) + couplingGain * (x(1) - x(6))) / ...
        parameters.lorentz.forceConstant_NpA;
        (carrierFeedback + carrierForce(k)) / parameters.motor.forceConstant_NpA];
    out.command_A(k) = command(1);
    command(1) = command(1) + injected(k);
    if controller.delaySamples == 0
        reference = command;
    else
        reference = buffer(:, end);
        buffer = [command, buffer(:, 1:end - 1)];
    end
    for substep = 1:steps
        [k1, q1, voltage_V] = rate(x, z);
        [k2, q2] = rate(x + step / 2 * k1, z + step / 2 * q1);
        [k3, q3] = rate(x + step / 2 * k2, z + step / 2 * q2);
        [k4, q4] = rate(x + step * k3, z + step * q3);
        x = x + step / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
        z = z + step / 6 * (q1 + 2 * q2 + 2 * q3 + q4);
        out.peakVoltage_V = max(out.peakVoltage_V, abs(voltage_V.'));
    end
end
out.saturated = any(out.peakVoltage_V >= limit.' - 1e-9);

    function [dx, dz, voltage] = rate(state, integral)
        difference = reference - state([5, 8]);
        voltage = min(max(Kp .* difference + Ki .* integral, -limit), limit);
        disturbance = -parameters.cable.drag_N * tanh(state(7) / 1e-3) + ...
            parameters.cogging.amplitude_N * sin(waveNumber * state(6));
        dx = A * state + B * voltage + G * disturbance;
        dz = difference;
    end
end

function [value, memory] = runSections(sections, memory, value)
for sectionIndex = 1:size(sections, 1)
    b = sections(sectionIndex, :);
    input = value;
    value = b(1) * input + memory(sectionIndex, 1);
    memory(sectionIndex, 1) = b(2) * input - b(4) * value + memory(sectionIndex, 2);
    memory(sectionIndex, 2) = b(3) * input - b(5) * value;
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
