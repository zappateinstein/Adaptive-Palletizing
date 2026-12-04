function [pool, discarded] = finishPool(pool, nBoxes, minDensity)
% Pool for bin construction (sections 3.1, 3.3): discard layers below
% minDensity, sort by density then load bearing, a box in at most 3 layers.
keepDens = [pool.dens] >= minDensity;
discarded = sum(~keepDens);
pool = pool(keepDens);
if isempty(pool)
    return;
end

% Sort: density first, then average load-bearing limit (both decreasing)
[~, idx] = sortrows([[pool.dens]' [pool.lb]'], [-1 -2]);
pool = pool(idx);

% A box may belong to at most 3 layers (best layers keep their boxes)
occurrences = zeros(1, nBoxes);
keep = false(1, numel(pool));
for k = 1:numel(pool)
    ids = pool(k).members;
    if all(occurrences(ids) < 3)
        keep(k) = true;
        occurrences(ids) = occurrences(ids) + 1;
    end
end
pool = pool(keep);
end