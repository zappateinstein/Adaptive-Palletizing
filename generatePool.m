function pool = generatePool(batch, subgroups, rules, palletW, palletD, ...
    allowRotation)
% Warm-start pool (section 3.1): one MaxRects layer per group and per
% placement rule, duplicates removed. No density filter and no sort here:
% they are applied at bin construction by finishPool, after column generation.
pool = struct('members', {}, 'pos', {}, 'rot', {}, 'dens', {}, ...
    'lb', {}, 'h', {}, 'm', {}, 'rule', {});

for g = 1:numel(subgroups)
    % MaxRects: boxes sorted in decreasing order of their collision area (section 3.1)
    [~, idx] = sort([batch(subgroups{g}).area_blk], 'descend');
    members = subgroups{g}(idx);

    for r = 1:numel(rules)
        [idxIn, pos, rot, dens] = buildLayer(batch(members), palletW, palletD, ...
            allowRotation, rules{r});
        if isempty(idxIn)
            continue;
        end
        sel = members(idxIn);
        layer = struct('members', sel, 'pos', pos, 'rot', rot, 'dens', dens, ...
            'lb', mean([batch(sel).load_limit]), ...
            'h', max([batch(sel).H]), 'm', sum([batch(sel).m]), 'rule', r);

        duplicate = false;
        for k = 1:numel(pool)
            if sameLayer(layer, pool(k), 1e-9)
                duplicate = true;
                break;
            end
        end
        if ~duplicate
            pool(end+1) = layer; %#ok<AGROW>
        end
    end
end
end