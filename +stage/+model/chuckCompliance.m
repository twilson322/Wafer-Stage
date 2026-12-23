function compliance = chuckCompliance(p)
%CHUCKCOMPLIANCE Quasi-static deflection of the measured point per newton (m/N), from the flexible mode.
w = 2 * pi * p.chuck.modeFrequency_Hz;
compliance = p.chuck.modeParticipation / (p.chuck.mass_kg * w^2);
end
