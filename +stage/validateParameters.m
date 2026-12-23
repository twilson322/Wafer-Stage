function validateParameters(parameters)
%VALIDATEPARAMETERS Rejects values that would make the model meaningless, naming the parameter.
check(parameters.chuck.mass_kg > 0 && parameters.carrier.mass_kg > 0, ...
    'chuck.mass_kg and carrier.mass_kg must be positive');
check(parameters.chuck.modeFrequency_Hz > 0 && ...
    parameters.chuck.modeFrequency_Hz < parameters.control.rate_Hz / 2, ...
    'chuck.modeFrequency_Hz must lie between zero and half of control.rate_Hz');
check(parameters.chuck.modeDamping > 0 && parameters.chuck.modeDamping < 1, ...
    'chuck.modeDamping must lie between 0 and 1');
steps = 1 / (parameters.control.rate_Hz * parameters.sim.step_s);
check(steps >= 1 && abs(steps - round(steps)) < 1e-9, 'sim.step_s must divide the control period');
check(parameters.scan.snap_mps4 > 0 && parameters.scan.jerk_mps3 > 0 && ...
    parameters.scan.acceleration_mps2 > 0 && parameters.scan.velocity_mps > 0, ...
    'scan limits must be positive');
stage.model.setpointTimes(parameters);
end

function check(condition, message)
if ~condition
    error('stage:invalidParameter', '%s', message);
end
end
