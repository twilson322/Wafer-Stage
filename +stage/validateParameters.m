function validateParameters(p)
%VALIDATEPARAMETERS Rejects values that would make the model meaningless, naming the parameter.
check(p.chuck.mass_kg > 0 && p.carrier.mass_kg > 0, 'chuck.mass_kg and carrier.mass_kg must be positive');
check(p.chuck.modeFrequency_Hz > 0 && p.chuck.modeFrequency_Hz < p.control.rate_Hz / 2, 'chuck.modeFrequency_Hz must lie between zero and half of control.rate_Hz');
check(p.chuck.modeDamping > 0 && p.chuck.modeDamping < 1, 'chuck.modeDamping must lie between 0 and 1');
steps = 1 / (p.control.rate_Hz * p.sim.step_s);
check(steps >= 1 && abs(steps - round(steps)) < 1e-9, 'sim.step_s must divide the control period');
check(p.scan.snap_mps4 > 0 && p.scan.jerk_mps3 > 0 && p.scan.acceleration_mps2 > 0 && p.scan.velocity_mps > 0, 'scan limits must be positive');
stage.model.setpointTimes(p);
end

function check(condition, message)
if ~condition
    error('stage:invalidParameter', '%s', message);
end
end
