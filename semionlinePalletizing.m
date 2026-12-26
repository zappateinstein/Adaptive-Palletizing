function plan = semionlinePalletizing(data, options)
arguments
    data (:,8) double
    options.BufferSize (1,1) double = 12
    options.PalletW (1,1) double = 0.8
    options.PalletD (1,1) double = 1.2
    options.MaxPalletWeight (1,1) double = 1000
    options.MaxPalletHeight (1,1) double = 0.8
    options.AllowRotation (1,1) logical = true
    options.MinLayerDensity (1,1) double = 0.5
    options.Verbose (1,1) logical = true
    options.PalletOrigin (1,2) double = [-0.4 0.1]
    options.PalletAxes (1,2) double = [-1 -1]
    options.RobotXY (1,2) double = [0 0]
    options.ReachMin (1,1) double = 0.5
    options.ReachMax (1,1) double = 1.25
    options.Clearance (1,1) double = exampleHelperClearance()
end

n = options.BufferSize;
palletW = options.PalletW;
palletD = options.PalletD;
MAX_PALLET_WEIGHT = options.MaxPalletWeight;
MAX_PALLET_HEIGHT = options.MaxPalletHeight;
R = [0, 0, 0, palletW, palletD, MAX_PALLET_HEIGHT];
palletID = 1;
results = zeros(0, 9);
rejected = [];
overflow = [];
events = [];
tol = 1e-9;
swapped = true;
c = options.Clearance;

% Boxes in arrival (planogram) order
boxes = struct('ID', num2cell(data(:,1)), 'L', num2cell(data(:,2)), ...
               'W', num2cell(data(:,3)), 'H', num2cell(data(:,4)), ...
               'm', num2cell(data(:,5)), 'row', num2cell((1:size(data,1))'));
i = 1;
buffer = zeros(0, 5);

[buffer, i, rejected] = fillBuffer(buffer, boxes, i, n, rejected, options.AllowRotation, c, palletW, palletD, tol, MAX_PALLET_HEIGHT);

while ~isempty(buffer)
    if isempty(R)
        palletID = palletID + 1;
        R = [0, 0, 0, palletW, palletD, MAX_PALLET_HEIGHT];
    end
    [s, sIdx] = selectResidualSpace(R, palletD, MAX_PALLET_HEIGHT);
    G = generatingBlocks(buffer(:, 2:4), palletW, palletD, 0.3, c, options.AllowRotation);
    bestBlock = chooseBestBlock(G, s, buffer(:, 2:4), c, options.AllowRotation, results(results(:, 2) == palletID, :));
    if isempty(bestBlock) 
        R(sIdx, :) = [];
        continue;
    end
    if ~isempty(bestBlock)
        for k = 1:numel(bestBlock.boxIdx)
            loc = bestBlock.boxes(k, :);
            bRow = bestBlock.boxIdx(k);
            x = s(1) + c * loc(1);
            y = s(2) + c * loc(2);
            z = s(3) + loc(3);
            rot = abs(loc(4) - buffer(bRow, 2)) > tol;
            results(end+1, :) = [buffer(bRow, 1), palletID, x, y, z, loc(4), loc(5), loc(6), rot]; %#ok<AGROW>
        end
        buffer(bestBlock.boxIdx, :) = [];
        [buffer, i, rejected] = fillBuffer(buffer, boxes, i, n, rejected, options.AllowRotation, c, palletW, palletD, tol, MAX_PALLET_HEIGHT);
        R = updateSpace(R, s, bestBlock, c, results(results(:, 2) == palletID, :));
    end
end
while swapped
    swapped = false;
    for k = 2:size(results,1)
        a = results(k-1,:);
        b = results(k,:);
        topA = a(5) + a(8);                                            
        topB = b(5) + b(8);                                          
        gapX = max(a(3),b(3)) - min(a(3)+a(6), b(3)+b(6));
        gapY = max(a(4),b(4)) - min(a(4)+a(7), b(4)+b(7));
        arrB = find(data(:,1) == b(1), 1);
        if  a(2) == b(2) && topB < topA - tol && b(5) < topA - tol ...
            && gapX < 0.1 && gapY < 0.1 && arrB <= n + k - 2
            swapped = true;
            results([k-1 k],:) = results([k k-1],:);
        end
    end
end
plan.results = results;
plan.rejected = rejected;
if isempty(results)
    plan.numPallets = 0;
else
    plan.numPallets = max(results(:, 2));
end

% Utilisation of each pallet, equation (1): box volume / (L x W x H)
k = plan.numPallets;
eta = zeros(1, k);
for j = 1:k
    onJ = results(:, 2) == j;
    eta(j) = sum(prod(results(onJ, 6:8), 2)) / (palletW * palletD * MAX_PALLET_HEIGHT);
end

% Equation (2): average over the first k-1 pallets (the last one is usually partial)
if k > 1
    Ut = mean(eta(1:k-1));
elseif k == 1
    Ut = eta(1);      % one pallet: (2) is not defined, use its own utilisation
else
    Ut = 0;           % zero pallets placed
end

plan.eta = eta;       % utilisation of each pallet (0..1)
plan.Ut  = Ut;        % paper's U_t
plan.palletW = palletW;
plan.palletD = palletD;
poses = palletToWorld(plan.results, options.PalletOrigin, options.PalletAxes, 0.144);
writematrix(poses, "place_poses.csv");
if options.Verbose
    fprintf("Le nombre de boites rejetées est de %d\n", numel(plan.rejected));
    fprintf('Utilisation per pallet       : %s %%\n', mat2str(round(100 * plan.eta, 1)));
    fprintf('U_t (first k-1 pallets)      : %.1f %%\n', 100 * plan.Ut);
end
end