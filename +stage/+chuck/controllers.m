function [sections, gains] = controllers(p, plate, g)
%CONTROLLERS One digital PID per direction, designed as Part 1's for that direction's mass or inertia, with
%   notches at the bending modes that the direction's forces drive and its sensors see. The plate's
%   symmetry keeps the others apart. sections{k} holds the cascade for direction k.
sections = cell(1, 6);
notched = {[], [], p.sixControl.verticalNotches, p.sixControl.tiltNotches, p.sixControl.tiltNotches, []};
for k = 1:6
    q = p;
    q.chuck.mass_kg = g.inertia(k);
    q.control.chuckCrossover_Hz = p.sixControl.crossover_Hz(k);
    design = stage.control.controllerDesign(q);
    cascade = design.chuck(1:2, :);
    for mode = notched{k}
        q.chuck.modeFrequency_Hz = plate.frequency_radps(mode) / (2 * pi);
        design = stage.control.controllerDesign(q);
        cascade = [cascade; design.chuck(3, :)]; %#ok<AGROW>
    end
    sections{k} = cascade;
end
gains.lead_s = design.feedforwardLead;
end
