function parameters = defaultParameters()
%DEFAULTPARAMETERS Every tunable value in the project, in SI units unless the name says otherwise.
%   Part 1 is one scan axis: a long-stroke carrier, a levitated short-stroke chuck with one flexible
%   mode, and the fourth-order setpoint both of them follow.
parameters.chuck.mass_kg = 20;
parameters.chuck.modeFrequency_Hz = 700;
parameters.chuck.modeDamping = 0.002;
% Product of the mode's shape at the actuator and at the sensor, relative to rigid motion. Negative
% means the two sit on opposite sides of a node, so the mode moves the sensor against the push.
parameters.chuck.modeParticipation = -0.5;
parameters.carrier.mass_kg = 80;

% Lorentz actuator between carrier and chuck, and the linear motor between frame and carrier.
parameters.lorentz = struct('forceConstant_NpA', 20, 'resistance_ohm', 2, 'inductance_H', 2e-3, ...
    'maxVoltage_V', 100);
parameters.motor = struct('forceConstant_NpA', 150, 'resistance_ohm', 1.5, 'inductance_H', ...
    10e-3, 'maxVoltage_V', 600);
parameters.currentLoop.bandwidth_Hz = 2000;

% The gravity compensator's stray stiffness and damping couple the chuck to the carrier.
parameters.coupling.stiffness_Npm = 500;
parameters.coupling.damping_Nspm = 10;
parameters.cable.stiffness_Npm = 200;
parameters.cable.drag_N = 5;
parameters.cogging.amplitude_N = 10;
parameters.cogging.pitch_m = 0.024;
parameters.sensor.noise_m = 0.1e-9;

parameters.control.rate_Hz = 10000;
parameters.control.delaySamples = 1;
parameters.control.chuckCrossover_Hz = 180;
parameters.control.carrierCrossover_Hz = 60;
parameters.control.integralShare = 0.08;
parameters.control.leadSpan = 6;
parameters.control.notchDepth = 0.05;
parameters.control.notchWidth = 0.25;
% Share of the coupling's spring force that the chuck's controller cancels from the measured offset
% between chuck and carrier. Below 1 because the stray stiffness is only known to about ten percent.
parameters.control.couplingCancelled = 0.9;

parameters.scan.velocity_mps = 0.5;
parameters.scan.acceleration_mps2 = 30;
parameters.scan.jerk_mps3 = 5000;
parameters.scan.snap_mps4 = 1.75e6;
parameters.scan.fieldLength_m = 0.033;
parameters.scan.slitWidth_m = 0.008;
parameters.scan.settle_s = 0.005;

% Imaging limits this project judges itself against, on the moving average and moving standard
% deviation of the servo error over the time the slit takes to pass a point.
parameters.limit.movingAverage_m = 1e-9;
parameters.limit.movingDeviation_m = 5e-9;

parameters.sim.step_s = 1e-5;
parameters.sim.seed = 11;
parameters.study.firstSnap_mps4 = 2.5e6;
parameters.study.firstCarrierCrossover_Hz = 20;
parameters.study.sineFrequencies_Hz = [30, 60, 120, 240, 400, 600, 690, 700, 710, 900, 1400];
parameters.study.settleTimes_s = 0:0.0005:0.015;
parameters.study.snapGainFactors = 0:0.125:2;
parameters.study.rampPeriods = 0.8:0.05:3.2;

% The whole chuck in six directions. It is a square plate whose bending modes come from finite
% elements. Its stiffness is cordierite ceramic's, and its mass includes the mirrors and the wafer
% clamp.
chuck.side_m = 0.4;
chuck.thickness_m = 0.030;
chuck.youngModulus_Pa = 1.4e11;
chuck.poissonRatio = 0.3;
chuck.elements = 12;
chuck.modes = 5;
chuck.modeDamping = 0.002;
% Vertical actuators sit near the corners and horizontal ones near the middle of each side, below
% the center of mass. Sensors read vertical and in-plane motion at the four corners.
chuck.verticalActuator_m = 0.15;
chuck.horizontalActuator_m = 0.17;
chuck.horizontalDrop_m = 0.012;
chuck.sensor_m = 0.19;
% Height of the wafer's surface above the center of mass.
chuck.surfaceHeight_m = 0.02;
% Stray stiffness and damping to the carrier in translation and rotation, per direction.
chuck.strayStiffness_Npm = [500, 500, 1500];
chuck.strayStiffness_Nmprad = [30, 30, 15];
chuck.strayDampingRatio = 0.1;
chuck.sensorNoise_m = 0.1e-9;
% What the controller does not know: the center of mass is off by this much and the mass by this
% share.
chuck.centerOffset_m = [0.2e-3, -0.1e-3, 0.1e-3];
chuck.massError = 0.003;
parameters.six = chuck;

parameters.sixControl.crossover_Hz = [180, 180, 180, 180, 180, 180];
% Bending modes with a notch in the vertical and in the two tilt controllers. The vertical forces do
% not drive the second mode, but its notch adds the phase that keeps the third one stable.
parameters.sixControl.verticalNotches = [2, 3];
parameters.sixControl.tiltNotches = 4;
% Vibration of the frame that holds the lens and the carrier: a floor spectrum of this RMS velocity
% in every third-octave band, passed by isolation mounts of this frequency.
parameters.floor.velocity_mps = 3e-6;
parameters.floor.isolation_Hz = 1;
parameters.floor.isolationDamping = 0.7;
parameters.floor.band_Hz = [1, 200];

% Learning from scan to scan: the force correction for the next scan is a filtered sum of the last
% one and the last error passed through an inverse model of the stage.
parameters.learning.trials = 10;
parameters.learning.gain = 0.8;
parameters.learning.bandwidth_Hz = 350;
parameters.learning.modelError = 0.9;

% Heat: light absorbed at the exposed field and part of the coils' losses at the actuators, against
% cooling to the surroundings.
parameters.heat.conductivity_WpmK = 4;
parameters.heat.capacity_JpkgK = 800;
parameters.heat.density_kgpm3 = 2500;
parameters.heat.expansion_pK = 1e-7;
parameters.heat.exposure_W = 2;
parameters.heat.coilLeakShare = 0.03;
parameters.heat.cooling_Wpm2K = 15;
parameters.heat.elements = 24;
parameters.lot.wafers = 25;
parameters.lot.fieldsAcross = 9;
parameters.lot.fieldsAlong = 7;
parameters.lot.fieldWidth_m = 0.026;
parameters.lot.waferRadius_m = 0.15;
parameters.lot.loadTime_s = 3;
% Stepping to the next field, and how well the alignment marks and the modeled heat are known.
parameters.lot.stepTime_s = 0.08;
parameters.lot.markNoise_m = 0.3e-9;
parameters.lot.modelHeatError = 0.15;
% Slow drift of the position sensors, as a random walk of this size over one hour.
parameters.lot.sensorDrift_mprtHour = 1e-9;
% Overlay limit this project judges itself against, three standard deviations over all fields.
parameters.limit.overlay_m = 3e-9;
end
