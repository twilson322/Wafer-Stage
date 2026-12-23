function result = setpoint(time, parameters)
%SETPOINT Position, velocity, acceleration, jerk and snap of the scan at the given times (s), from
%   the exact integrals of its piecewise-constant snap.
elapsed = stage.model.setpointTimes(parameters);
snap = parameters.scan.snap_mps4;
snapRamp = elapsed.snapRamp;
jerkHold = elapsed.jerkHold;
jerkPulse = [0, snapRamp, snapRamp + jerkHold, 2 * snapRamp + jerkHold];
signs = [1, -1, -1, 1];
starts = [0, elapsed.rise + elapsed.accelerationHold, elapsed.exposeEnd, ...
    elapsed.exposeEnd + elapsed.rise + elapsed.accelerationHold];
pulses = [1, -1, -1, 1];
result = struct('position', zeros(size(time)), 'velocity', zeros(size(time)), 'acceleration', ...
    zeros(size(time)), 'jerk', zeros(size(time)), 'snap', zeros(size(time)));
for phaseIndex = 1:4
    for n = 1:4
        since = max(time - starts(phaseIndex) - jerkPulse(n), 0);
        step = pulses(phaseIndex) * signs(n) * snap;
        result.snap = result.snap + step * (time >= starts(phaseIndex) + jerkPulse(n));
        result.jerk = result.jerk + step * since;
        result.acceleration = result.acceleration + step * since.^2 / 2;
        result.velocity = result.velocity + step * since.^3 / 6;
        result.position = result.position + step * since.^4 / 24;
    end
end
end
