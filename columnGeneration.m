function pool = columnGeneration( ...
    batch, pool, subgroups, palletW, palletD, allowRotation, verbose)
% Column generation (section 3.1): iterate between the restricted master
% problem [RMP] (linprog, dual prices of the boxes) and the pricing problem
% (knapsack per group and per layer height, intlinprog). A layer is added
% when its reduced cost  h - sum(lambda_i)  is negative; stop when none is.

nBoxes = numel(batch);

maxIter = 50;
tol = 1e-6;

% STEP 0: Ensure every box appears in the master
covered = false(nBoxes,1);

for k = 1:numel(pool)
    covered(pool(k).members) = true;
end

uncovered = find(~covered);

for i = uncovered'

    [singleLayer, feasible] = checkCandidate( ...
        batch, i, palletW, palletD, allowRotation);

    if feasible
        pool(end+1) = singleLayer;
    else
        error('Unable to create a singleton layer for box %d', i);
    end

end

for iter = 1:maxIter

    % STEP 1: Solve restricted master problem
    [alpha, lambdaBox] = solveMaster(pool, nBoxes);

    % STEP 2: Search all load-bearing subgroups
    bestCost = inf;
    bestLayer = [];

    for g = 1:numel(subgroups)

        % STEP 2.1: Extract subgroup indices
        groupIndices = subgroups{g};

        % STEP 2.2: Extract subgroup boxes
        groupBatch = batch(groupIndices);

        % STEP 2.3: Extract subgroup dual prices
        groupLambda = lambdaBox(groupIndices);

        % STEP 2.4: Solve pricing problem
        [selectedLocal, cost] = solvePricing( ...
            groupBatch, groupLambda, palletW, palletD);
        if isempty(selectedLocal) || cost >= -tol
            continue;
        end

        % STEP 2.5: Convert local indices to batch indices
        selected = groupIndices(selectedLocal);
        [newLayer, feasible] = checkCandidate( ...
            batch, selected, palletW, palletD, allowRotation);
        
        % STEP 2.6: Verify geometry
        if ~feasible
           continue;
        end

        % STEP 2.7: Check for duplicate columns
        duplicate = false;

        for k = 1:numel(pool)

           if isequal(sort(newLayer.members(:)), ...
               sort(pool(k).members(:)))
              duplicate = true;
              break;
           end

        end

        if duplicate
           continue;
        end

        % STEP 2.8: Calculate actual reduced cost
        actualCost = newLayer.h - ...
                     sum(lambdaBox(newLayer.members));

        % STEP 2.9: Keep the best improving candidate
        if actualCost < -tol && actualCost < bestCost
           bestCost = actualCost;
           bestLayer = newLayer; 
        end

    end
    % STEP 3: Add best layer or stop
    if isempty(bestLayer)
        if verbose
            fprintf('Column generation stopped at iteration %d\n', iter);
        end
        break;
    end
    pool(end+1) = bestLayer; %#ok<AGROW>
    if verbose
        fprintf('Iteration %d: added layer with %d boxes, reduced cost = %.6f\n', ...
                iter, numel(bestLayer.members), bestCost);
    end
end
end