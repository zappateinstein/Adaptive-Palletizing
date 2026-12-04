function [alpha, lambdaBox] = solveMaster(pool, nBoxes)
% Restricted master problem [RMP] (section 3.1), linear relaxation:
%   min sum(o_l alpha_l)  s.t.  sum_l z_il alpha_l >= 1 for every box i, alpha >= 0
% lambdaBox: dual price of the covering constraint of each box.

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

[alpha, ~, exitflag, ~, lambda] = linprog( ...
    f, A, b, [], [], lb, [], optionsLP);

if exitflag <= 0
    error('Master problem was not solved successfully.');
end

% STEP 7: Extract dual prices
lambdaBox = lambda.ineqlin;


end