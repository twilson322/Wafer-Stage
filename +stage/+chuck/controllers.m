function [sections, gains] = controllers(parameters, plate, geometry)
%CONTROLLERS One digital PID per direction, designed as Part 1's for that direction's mass or
%   inertia, with notches at the bending modes that the direction's forces drive and its sensors
%   see. The plate's symmetry keeps the others apart. sections{k} holds the cascade for direction k.
sections = cell(1, 6);
notched = {[], [], parameters.sixControl.verticalNotches, parameters.sixControl.tiltNotches, ...
    parameters.sixControl.tiltNotches, []};
for axisIndex = 1:6
    variant = parameters;
    variant.chuck.mass_kg = geometry.inertia(axisIndex);
    variant.control.chuckCrossover_Hz = parameters.sixControl.crossover_Hz(axisIndex);
    design = stage.control.controllerDesign(variant);
    cascade = design.chuck(1:2, :);
    for mode = notched{axisIndex}
        variant.chuck.modeFrequency_Hz = plate.frequency_radps(mode) / (2 * pi);
        design = stage.control.controllerDesign(variant);
        cascade = [cascade; design.chuck(3, :)]; %#ok<AGROW>
    end
    sections{axisIndex} = cascade;
end
gains.lead_s = design.feedforwardLead;
end
