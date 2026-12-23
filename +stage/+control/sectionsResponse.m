function H = sectionsResponse(sections, z)
%SECTIONSRESPONSE Frequency response of a cascade of second-order sections at the points z.
H = ones(size(z));
for sectionIndex = 1:size(sections, 1)
    section = sections(sectionIndex, :);
    H = H .* (section(1) + section(2) ./ z + section(3) ./ z.^2) ./ ...
        (1 + section(4) ./ z + section(5) ./ z.^2);
end
end
