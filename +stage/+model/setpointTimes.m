function t = setpointTimes(p)
%SETPOINTTIMES Segment lengths (s) of the fourth-order setpoint. Acceleration rises through a jerk
%   trapezoid whose ramps last snapRamp, holds, and falls the same way. The scan then runs at constant
%   velocity for the settling time plus the time the field needs to pass the slit.
s = p.scan;
t.snapRamp = s.jerk_mps3 / s.snap_mps4;
t.jerkHold = s.acceleration_mps2 / s.jerk_mps3 - t.snapRamp;
t.rise = 2 * t.snapRamp + t.jerkHold;
t.accelerationHold = s.velocity_mps / s.acceleration_mps2 - t.rise;
if t.jerkHold < 0 || t.accelerationHold < 0
    error('stage:invalidParameter', 'scan.snap_mps4 and scan.jerk_mps3 are too low to reach scan.acceleration_mps2 before scan.velocity_mps');
end
t.accelerate = 2 * t.rise + t.accelerationHold;
t.slit = s.slitWidth_m / s.velocity_mps;
t.expose = (s.fieldLength_m + s.slitWidth_m) / s.velocity_mps;
t.exposeStart = t.accelerate + s.settle_s;
t.exposeEnd = t.exposeStart + t.expose;
t.finish = t.exposeEnd + t.accelerate;
end
