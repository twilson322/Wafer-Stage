function times = setpointTimes(parameters)
%SETPOINTTIMES Segment lengths (s) of the fourth-order setpoint. Acceleration rises through a jerk
%   trapezoid whose ramps last snapRamp, holds, and falls the same way. The scan then runs at
%   constant velocity for the settling time plus the time the field needs to pass the slit.
scan = parameters.scan;
times.snapRamp = scan.jerk_mps3 / scan.snap_mps4;
times.jerkHold = scan.acceleration_mps2 / scan.jerk_mps3 - times.snapRamp;
times.rise = 2 * times.snapRamp + times.jerkHold;
times.accelerationHold = scan.velocity_mps / scan.acceleration_mps2 - times.rise;
if times.jerkHold < 0 || times.accelerationHold < 0
    error('stage:invalidParameter', ...
        ['scan.snap_mps4 and scan.jerk_mps3 are too low to reach scan.acceleration_mps2 ' ...
        'before scan.velocity_mps']);
end
times.accelerate = 2 * times.rise + times.accelerationHold;
times.slit = scan.slitWidth_m / scan.velocity_mps;
times.expose = (scan.fieldLength_m + scan.slitWidth_m) / scan.velocity_mps;
times.exposeStart = times.accelerate + scan.settle_s;
times.exposeEnd = times.exposeStart + times.expose;
times.finish = times.exposeEnd + times.accelerate;
end
