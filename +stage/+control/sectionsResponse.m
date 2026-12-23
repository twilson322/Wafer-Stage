function H = sectionsResponse(sections, z)
%SECTIONSRESPONSE Frequency response of a cascade of second-order sections at the points z.
H = ones(size(z));
for n = 1:size(sections, 1)
    r = sections(n, :);
    H = H .* (r(1) + r(2) ./ z + r(3) ./ z.^2) ./ (1 + r(4) ./ z + r(5) ./ z.^2);
end
end
