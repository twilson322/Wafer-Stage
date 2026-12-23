function sys = plant(parameters, plate, geometry)
%PLANT The chuck's six motions and bending modes, sampled exactly at the controller's rate. Inputs
%   are the eight actuator forces wanted by the controller and the six motions of the carrier, which
%   the stray stiffness and damping pass on. The current loops lag the forces. States are [motion;
%   motion rate; actual forces].
six = parameters.six;
size_ = 6 + six.modes;
stray = [six.strayStiffness_Npm, six.strayStiffness_Nmprad];
strayDamping = 2 * six.strayDampingRatio * sqrt(stray .* geometry.inertia);
stiffness = diag([stray, plate.frequency_radps'.^2]);
damping = diag([strayDamping, 2 * six.modeDamping * plate.frequency_radps']);
n = 2 * size_ + 8;
A = zeros(n);
motion = 1:size_;
rate = size_ + motion;
force = 2 * size_ + (1:8);
A(motion, rate) = eye(size_);
A(rate, motion) = -geometry.massMatrix \ stiffness;
A(rate, rate) = -geometry.massMatrix \ damping;
A(rate, force) = geometry.massMatrix \ geometry.actuation;
bandwidth = 2 * pi * parameters.currentLoop.bandwidth_Hz;
A(force, force) = -bandwidth * eye(8);
B = zeros(n, 14);
B(force, 1:8) = bandwidth * eye(8);
B(rate(1:6), 9:14) = geometry.massMatrix(1:6, 1:6) \ diag(stray);
T = 1 / parameters.control.rate_Hz;
block = expm([A, B; zeros(14, n + 14)] * T);
sys.A = block(1:n, 1:n);
sys.B = block(1:n, n + (1:8));
sys.G = block(1:n, n + 9:end);
sys.C = [geometry.sensing, zeros(8, size_ + 8)];
sys.motion = motion;
sys.period = T;
end
