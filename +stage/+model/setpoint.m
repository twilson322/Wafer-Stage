function r = setpoint(time, p)
%SETPOINT Position, velocity, acceleration, jerk and snap of the scan at the given times (s), from the
%   exact integrals of its piecewise-constant snap.
t = stage.model.setpointTimes(p);
s = p.scan.snap_mps4;
a = t.snapRamp;
b = t.jerkHold;
jerkPulse = [0, a, a + b, 2 * a + b];
signs = [1, -1, -1, 1];
starts = [0, t.rise + t.accelerationHold, t.exposeEnd, t.exposeEnd + t.rise + t.accelerationHold];
pulses = [1, -1, -1, 1];
r = struct('position', zeros(size(time)), 'velocity', zeros(size(time)), 'acceleration', zeros(size(time)), 'jerk', zeros(size(time)), 'snap', zeros(size(time)));
for m = 1:4
    for n = 1:4
        since = max(time - starts(m) - jerkPulse(n), 0);
        step = pulses(m) * signs(n) * s;
        r.snap = r.snap + step * (time >= starts(m) + jerkPulse(n));
        r.jerk = r.jerk + step * since;
        r.acceleration = r.acceleration + step * since.^2 / 2;
        r.velocity = r.velocity + step * since.^3 / 6;
        r.position = r.position + step * since.^4 / 24;
    end
end
end
