
%% TEST solvePricing

clear;
clc;

palletW = 0.8;
palletD = 0.6;

L = [0.4; 0.4; 0.6; 0.6];
W = [0.4; 0.4; 0.4; 0.4];
H = [0.2; 0.2; 0.3; 0.4];

lambdaBox = [0.10; 0.10; 0.15; 0.05];

for i = 1:4
    batch(i).L = L(i);
    batch(i).W = W(i);
    batch(i).H = H(i);
    batch(i).area = L(i)*W(i);
end

[selected, reducedCost] = solvePricing( ...
    batch, lambdaBox, palletW, palletD);

disp('Selected boxes:');
disp(selected);

fprintf('Reduced cost: %.4f\n', reducedCost);

function [alpha, lambdaBox] = solveMaster(pool, nBoxes)

nLayers = numel(pool);

% STEP 1: Construct membership matrix
Z = zeros(nBoxes, nLayers);

for l = 1:nLayers

    members = pool(l).members;

    for i = 1:nBoxes
        if any(members == i)
            Z(i,l) = 1;
        end
    end

end  % End of the loop constructing Z

% STEP 2: Objective vector
f = [pool.h]';

% STEP 3: Inequality constraints
A = -Z;
b = -ones(nBoxes,1);

% STEP 4: Lower bounds
lb = zeros(nLayers,1);

% STEP 5: Check whether all boxes are covered
uncovered = find(sum(Z,2) == 0);

if ~isempty(uncovered)
    error('Some boxes have no candidate layer: %s', ...
        mat2str(uncovered'));
end

% STEP 6: Solve linear program
optionsLP = optimoptions('linprog','Display','off');

[alpha, fval, exitflag, output, lambda] = linprog( ...
    f, A, b, [], [], lb, [], optionsLP);

if exitflag <= 0
    error('Master problem was not solved successfully.');
end

% STEP 7: Extract dual prices
lambdaBox = lambda.ineqlin;


end

function [selected, reducedCost] = solvePricing( ...
    batch, lambdaBox, palletW, palletD)

nBoxes = numel(batch);

% Default outputs
selected = [];
reducedCost = inf;

% Step 1: Retrieve box dimensions
areas = [batch.area]';
heights = [batch.H]';

% Step 2: Possible layer heights
possibleHeights = unique(heights);

% Step 3: Try each possible height
for o = possibleHeights'

    % TODO: Construct objective vector
    f = -lambdaBox;
    A = areas';
    b = palletW * palletD;
    % TODO: Construct area constraint
    intcon = 1:nBoxes;
    % TODO: Define integer variables
    lb = zeros(nBoxes,1);
    ub = ones(nBoxes,1);
    % TODO: Define bounds and height eligibility
    tooTall = heights > o;
    ub(tooTall) = 0;
    % TODO: Call intlinprog
    optionsIP = optimoptions('intlinprog','Display','off');
    [z, fval, exitflag] = intlinprog( ...
    f, intcon, A, b, [], [], lb, ub, optionsIP);
    % TODO: Calculate reduced cost
    if exitflag <= 0
        continue;
    end

    cost = o + fval;

    if cost < reducedCost
        reducedCost = cost;
        selected = find(z > 0.5);
    end
    selectedBoxes = batch(selected);
    [idxIn, pos, rot, dens] = buildLayer( ...
        selectedBoxes, palletW, palletD, true, 'BSSF');
end
end