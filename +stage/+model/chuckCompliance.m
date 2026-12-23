function compliance = chuckCompliance(parameters)
%CHUCKCOMPLIANCE Quasi-static deflection of the measured point per newton (m/N), from the flexible
%mode.
mode_radps = 2 * pi * parameters.chuck.modeFrequency_Hz;
compliance = parameters.chuck.modeParticipation / (parameters.chuck.mass_kg * mode_radps^2);
end
