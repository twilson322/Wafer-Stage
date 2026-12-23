function testSetpointLimits()
% The setpoint respects every limit, scans at the set velocity through the exposure, ends at rest, and its
% position matches numerical integration of its own acceleration.
p = stage.defaultParameters();
t = stage.model.setpointTimes(p);
time = (0:1e-6:t.finish).';
r = stage.model.setpoint(time, p);
assert(abs(max(r.acceleration) - p.scan.acceleration_mps2) < 1e-6, 'peak acceleration %.6f', max(r.acceleration));
assert(abs(max(abs(r.jerk)) - p.scan.jerk_mps3) < 1e-3, 'peak jerk %.6f', max(abs(r.jerk)));
assert(abs(max(abs(r.snap)) - p.scan.snap_mps4) < 1, 'peak snap %.6f', max(abs(r.snap)));
scanning = time > t.exposeStart & time < t.exposeEnd;
assert(max(abs(r.velocity(scanning) - p.scan.velocity_mps)) < 1e-12, 'velocity is not constant during exposure');
assert(abs(r.velocity(end)) < 1e-9, 'the stage does not end at rest');
position = cumtrapz(time, cumtrapz(time, r.acceleration));
assert(max(abs(position - r.position)) < 1e-9, 'position differs from integrated acceleration by %.2e m', max(abs(position - r.position)));
end
