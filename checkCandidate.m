function [newLayer, feasible] = checkCandidate( ...
    batch, selected, palletW, palletD, allowRotation)
% Geometric check of a pricing candidate (section 3.1): the selected boxes
% are sorted by decreasing collision area and placed with MaxRects using every rule.
% The densest layer is kept; it may contain only part of the selected boxes
% (partial layer), its reduced cost is recomputed by the caller.
newLayer = [];
feasible = false;

% Sort the selected boxes by decreasing collision area (MaxRects order)
selectedBoxes = batch(selected);
[~, idx] = sort([selectedBoxes.area_blk], 'descend');
selectedBoxes = selectedBoxes(idx);
selected = selected(idx);

rules = {'BSSF', 'BLSF', 'BAF', 'BL'};
bestDens = -inf;
for r = 1:numel(rules)
    [idxIn, pos, rot, dens] = buildLayer(selectedBoxes, palletW, palletD, ...
        allowRotation, rules{r});
    if ~isempty(idxIn) && dens > bestDens
        feasible = true;
        bestDens = dens;
        newLayer = struct('members', selected(idxIn), 'pos', pos, 'rot', rot, ...
            'dens', dens, ...
            'lb', mean([selectedBoxes(idxIn).load_limit]), ...
            'h', max([selectedBoxes(idxIn).H]), ...
            'm', sum([selectedBoxes(idxIn).m]), 'rule', r);
    end
end
end