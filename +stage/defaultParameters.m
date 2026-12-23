function p = defaultParameters()
%DEFAULTPARAMETERS Every tunable value in the project, in SI units unless the name says otherwise.
%   Part 1 is one scan axis: a long-stroke carrier, a levitated short-stroke chuck with one flexible mode,
%   and the fourth-order setpoint both of them follow.
p.chuck.mass_kg = 20;
p.chuck.modeFrequency_Hz = 700;
p.chuck.modeDamping = 0.002;
% Product of the mode's shape at the actuator and at the sensor, relative to rigid motion. Negative means
% the two sit on opposite sides of a node, so the mode moves the sensor against the push.
p.chuck.modeParticipation = -0.5;
p.carrier.mass_kg = 80;

% Lorentz actuator between carrier and chuck, and the linear motor between frame and carrier.
p.lorentz = struct('forceConstant_NpA', 20, 'resistance_ohm', 2, 'inductance_H', 2e-3, 'maxVoltage_V', 100);
p.motor = struct('forceConstant_NpA', 150, 'resistance_ohm', 1.5, 'inductance_H', 10e-3, 'maxVoltage_V', 600);
p.currentLoop.bandwidth_Hz = 2000;

% The gravity compensator's stray stiffness and damping couple the chuck to the carrier.
p.coupling.stiffness_Npm = 500;
p.coupling.damping_Nspm = 10;
p.cable.stiffness_Npm = 200;
p.cable.drag_N = 5;
p.cogging.amplitude_N = 10;
p.cogging.pitch_m = 0.024;
p.sensor.noise_m = 0.1e-9;

p.control.rate_Hz = 10000;
p.control.delaySamples = 1;
p.control.chuckCrossover_Hz = 180;
p.control.carrierCrossover_Hz = 60;
p.control.integralShare = 0.08;
p.control.leadSpan = 6;
p.control.notchDepth = 0.05;
p.control.notchWidth = 0.25;
% Share of the coupling's spring force that the chuck's controller cancels from the measured offset between
% chuck and carrier. Below 1 because the stray stiffness is only known to about ten percent.
p.control.couplingCancelled = 0.9;

p.scan.velocity_mps = 0.5;
p.scan.acceleration_mps2 = 30;
p.scan.jerk_mps3 = 5000;
p.scan.snap_mps4 = 1.75e6;
p.scan.fieldLength_m = 0.033;
p.scan.slitWidth_m = 0.008;
p.scan.settle_s = 0.005;

% Imaging limits this project judges itself against, on the moving average and moving standard deviation
% of the servo error over the time the slit takes to pass a point.
p.limit.movingAverage_m = 1e-9;
p.limit.movingDeviation_m = 5e-9;

p.sim.step_s = 1e-5;
p.sim.seed = 11;
p.study.firstSnap_mps4 = 2.5e6;
p.study.firstCarrierCrossover_Hz = 20;
p.study.sineFrequencies_Hz = [30, 60, 120, 240, 400, 600, 690, 700, 710, 900, 1400];
p.study.settleTimes_s = 0:0.0005:0.015;
p.study.snapGainFactors = 0:0.125:2;
p.study.rampPeriods = 0.8:0.05:3.2;

% The whole chuck in six directions. It is a square plate whose bending modes come from finite elements.
% Its stiffness is cordierite ceramic's, and its mass includes the mirrors and the wafer clamp.
c.side_m = 0.4;
c.thickness_m = 0.030;
c.youngModulus_Pa = 1.4e11;
c.poissonRatio = 0.3;
c.elements = 12;
c.modes = 5;
c.modeDamping = 0.002;
% Vertical actuators sit near the corners and horizontal ones near the middle of each side, below the
% center of mass. Sensors read vertical and in-plane motion at the four corners.
c.verticalActuator_m = 0.15;
c.horizontalActuator_m = 0.17;
c.horizontalDrop_m = 0.012;
c.sensor_m = 0.19;
% Height of the wafer's surface above the center of mass.
c.surfaceHeight_m = 0.02;
% Stray stiffness and damping to the carrier in translation and rotation, per direction.
c.strayStiffness_Npm = [500, 500, 1500];
c.strayStiffness_Nmprad = [30, 30, 15];
c.strayDampingRatio = 0.1;
c.sensorNoise_m = 0.1e-9;
% What the controller does not know: the center of mass is off by this much and the mass by this share.
c.centerOffset_m = [0.2e-3, -0.1e-3, 0.1e-3];
c.massError = 0.003;
p.six = c;

p.sixControl.crossover_Hz = [180, 180, 180, 180, 180, 180];
% Bending modes with a notch in the vertical and in the two tilt controllers. The vertical forces do not
% drive the second mode, but its notch adds the phase that keeps the third one stable.
p.sixControl.verticalNotches = [2, 3];
p.sixControl.tiltNotches = 4;
% Vibration of the frame that holds the lens and the carrier: a floor spectrum of this RMS velocity in
% every third-octave band, passed by isolation mounts of this frequency.
p.floor.velocity_mps = 3e-6;
p.floor.isolation_Hz = 1;
p.floor.isolationDamping = 0.7;
p.floor.band_Hz = [1, 200];

% Learning from scan to scan: the force correction for the next scan is a filtered sum of the last one
% and the last error passed through an inverse model of the stage.
p.learning.trials = 10;
p.learning.gain = 0.8;
p.learning.bandwidth_Hz = 350;
p.learning.modelError = 0.9;

% Heat: light absorbed at the exposed field and part of the coils' losses at the actuators, against
% cooling to the surroundings.
p.heat.conductivity_WpmK = 4;
p.heat.capacity_JpkgK = 800;
p.heat.density_kgpm3 = 2500;
p.heat.expansion_pK = 1e-7;
p.heat.exposure_W = 2;
p.heat.coilLeakShare = 0.03;
p.heat.cooling_Wpm2K = 15;
p.heat.elements = 24;
p.lot.wafers = 25;
p.lot.fieldsAcross = 9;
p.lot.fieldsAlong = 7;
p.lot.fieldWidth_m = 0.026;
p.lot.waferRadius_m = 0.15;
p.lot.loadTime_s = 3;
% Stepping to the next field, and how well the alignment marks and the modeled heat are known.
p.lot.stepTime_s = 0.08;
p.lot.markNoise_m = 0.3e-9;
p.lot.modelHeatError = 0.15;
% Slow drift of the position sensors, as a random walk of this size over one hour.
p.lot.sensorDrift_mprtHour = 1e-9;
% Overlay limit this project judges itself against, three standard deviations over all fields.
p.limit.overlay_m = 3e-9;
end
