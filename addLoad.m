function loadOn = addLoad(loadOn, results, pos, mass, palletID, z)
% Load-bearing graph update (section 3.3): the mass of a box resting at height
% z is shared among its supporters in proportion to the SUPPORTED area
% (shares sum to 100 %), then passed down recursively to the deck.
tol = 1e-9;
if z <= tol
    return;                      % the deck carries the load
end
supIdx = find(results(:, 2) == palletID & ...
    abs(results(:, 5) + results(:, 8) - z) <= 0.01);
overlapAreas = zeros(numel(supIdx), 1);
for k = 1:numel(supIdx)
    b = results(supIdx(k), [3 4 6 7]);
    overlapX = max(0, min(pos(1)+pos(3), b(1)+b(3)) - max(pos(1), b(1)));
    overlapY = max(0, min(pos(2)+pos(4), b(2)+b(4)) - max(pos(2), b(2)));
    overlapAreas(k) = overlapX * overlapY;
end
totalOverlap = sum(overlapAreas);
if totalOverlap <= tol
    error('addLoad:NoSupport', 'No supporting box found at z = %.3f m', z);
end
for k = 1:numel(supIdx)
    if overlapAreas(k) <= tol
        continue;
    end
    j = supIdx(k);
    transferred = overlapAreas(k) / totalOverlap * mass;
    loadOn(j) = loadOn(j) + transferred;
    loadOn = addLoad(loadOn, results, results(j, [3 4 6 7]), transferred, ...
        palletID, results(j, 5));
end
end