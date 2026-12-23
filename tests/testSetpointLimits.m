function testSetpointLimits()
% The setpoint respects every limit, scans at the set velocity through the exposure, ends at rest,
% and its position matches numerical integration of its own acceleration.
parameters = stage.defaultParameters();
times = stage.model.setpointTimes(parameters);
time = (0:1e-6:times.finish).';
result = stage.model.setpoint(time, parameters);
assert(abs(max(result.acceleration) - parameters.scan.acceleration_mps2) < 1e-6, ...
    'peak acceleration %.6f', max(result.acceleration));
assert(abs(max(abs(result.jerk)) - parameters.scan.jerk_mps3) < 1e-3, 'peak jerk %.6f', ...
    max(abs(result.jerk)));
assert(abs(max(abs(result.snap)) - parameters.scan.snap_mps4) < 1, 'peak snap %.6f', ...
    max(abs(result.snap)));
scanning = time > times.exposeStart & time < times.exposeEnd;
assert(max(abs(result.velocity(scanning) - parameters.scan.velocity_mps)) < 1e-12, ...
    'velocity is not constant during exposure');
assert(abs(result.velocity(end)) < 1e-9, 'the stage does not end at rest');
position = cumtrapz(time, cumtrapz(time, result.acceleration));
assert(max(abs(position - result.position)) < 1e-9, ...
    'position differs from integrated acceleration by %.2e m', ...
    max(abs(position - result.position)));
end
