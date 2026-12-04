function [selected, reducedCost] = solvePricing(batch, lambdaBox, palletW, palletD)
% Relaxed pricing problem (section 3.1): placement constraints (4)-(10)
% ignored. For each possible layer height o, choose the boxes with h <= o
% that maximise sum(lambda_i) under the area limit sum(w_blk d_blk) <= W D.
% reducedCost = o - sum(lambda_i). A tiny cost per box (1e-6) avoids
% adding boxes whose dual price is zero.
nBoxes = numel(batch);
selected = [];
reducedCost = inf;

areas = [batch.area_blk]';
heights = [batch.H]';
optionsIP = optimoptions('intlinprog', 'Display', 'off');

for o = unique(heights)'
    f = -lambdaBox + 1e-6;                    % maximise sum(lambda) -> minimise -sum
    A = areas';  b = palletW * palletD;       % collision area of the layer <= pallet area
    lb = zeros(nBoxes, 1);  ub = ones(nBoxes, 1);
    ub(heights > o) = 0;                      % only boxes not taller than o
    [z, fval, exitflag] = intlinprog(f, 1:nBoxes, A, b, [], [], lb, ub, optionsIP);
    if exitflag <= 0
        continue;
    end
    cost = o + fval;                          % o - sum(lambda_i) (+ tiny cost)
    if cost < reducedCost
        reducedCost = cost;
        selected = find(z > 0.5);
    end
end
end