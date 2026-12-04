function [idxIn, pos, rot, dens] = buildLayer(groupBoxes, palletW, palletD, allowRotation, rule)
% MaxRects with the placement rule given by RULE, optional 90 deg rotation.
% groupBoxes must already be sorted by decreasing collision area (section 3.1).
% idxIn : positions (in groupBoxes) of the placed boxes, in placement order
% pos   : [x y w d] of each placed REAL box, centered inside its collision block
% dens  : sum(w*d) / (palletW*palletD)  (physical cardboard density)
tol = 1e-9;
F = [0 0 palletW palletD];          % free rectangles [x y w d]
idxIn = [];  pos = zeros(0, 4);  rot = [];
nOrient = 1 + double(allowRotation);
for k = 1:numel(groupBoxes)
    best = [];  best_real = [];  best1 = inf;  best2 = inf;
    realDims = [groupBoxes(k).L groupBoxes(k).W;         % orientation 0
        groupBoxes(k).W groupBoxes(k).L];        % orientation 1
    dims = [groupBoxes(k).L_blk groupBoxes(k).W_blk;     % orientation 0
        groupBoxes(k).W_blk groupBoxes(k).L_blk];    % orientation 1
    for r = 1:nOrient
        w_blk = dims(r, 1);  d_blk = dims(r, 2);
        w_real = realDims(r, 1);  d_real = realDims(r, 2);
        for f = 1:size(F, 1)
            if w_blk <= F(f, 3) + tol && d_blk <= F(f, 4) + tol
                [s1, s2] = ruleScores(rule, w_blk, d_blk, F(f, :));
                if s1 < best1 - tol || (abs(s1 - best1) <= tol && s2 < best2 - tol)
                    best1 = s1;
                    best2 = s2;
                    best = [F(f, 1) F(f, 2) w_blk d_blk r-1];
                    best_real = [F(f, 1)+(w_blk - w_real)/2 F(f, 2)+(d_blk - d_real)/2 w_real d_real r-1];
                end
            end
        end
    end
    if isempty(best)
        continue;   % does not fit in this layer
    end
    idxIn(end+1) = k;                 %#ok<AGROW>
    pos(end+1, :) = best_real(1:4);   %#ok<AGROW>
    rot(end+1) = best(5);             %#ok<AGROW>
    F = splitFreeRects(F, best(1:4));
end
dens = sum(pos(:, 3) .* pos(:, 4)) / (palletW * palletD);
end
