function plan = computePalletPlan(data, options)
%COMPUTEPALLETPLAN Pallet Loading Problem following Gzara, Elhedhli & Yildiz (2020)
%   plan = computePalletPlan(data) builds pallets with the layer based method
%   of the paper (EJOR 287, sections 3.1 to 3.4). data has one row per box:
%   [ID L W H m X_start Y_start Z_start].
%
%   Method (one batch of BatchSize boxes at a time, section 3.4):
%     1. 30 % load-bearing groups (section 3.3)
%     2. Pool of layers (section 3.1):
%        a. warm start: every group x every MaxRects rule (Jylanki, 2010)
%        b. column generation: restricted master problem (linprog) gives the
%           dual price of each box; the pricing problem, a knapsack per
%           group and per layer height (intlinprog), proposes a layer with
%           negative reduced cost; MaxRects checks it can be placed
%        c. at bin construction: layers < 50 % discarded, pool sorted by
%           density then average load-bearing limit (3.3), a box in at
%           most 3 layers
%     4. Pallets built one at a time: the first layer of the pool that fits
%        (height, weight), is supported (70 % / 4 corners, 3.2) and respects
%        load bearing (graph, 3.3) is placed; layers sharing a box are
%        removed from the pool; when none fits, a new pallet is started.
%        A layer that is not supported is first spaced on the layer below
%        with the SOCP model [SMLSOCP] of section 3.2 (coneprog), then its
%        real support is checked again.
%     5. Leftover boxes placed with an extreme point heuristic, alternating
%        short and tall boxes (sections 3.1 and 3.4)
%   SOCP spacing: for the intended supporters of each box (boxes it already
%   overlaps, else the nearest one), s = xmax - xmin, so s equals the real
%   overlap side. This tightens the paper's relaxation, in which s is only
%   bounded from below and the solver can report support that does not exist.
%   Implementation details not described in the paper: a one-box layer is
%   added for every box not covered by the warm start, so the master problem
%   is feasible (these layers are < 50 % and never reach the pallets); boxes
%   of a group must have the same height (10 mm), which keeps the layers
%   uniform in height.
%   Column generation needs the Optimization Toolbox (linprog, intlinprog);
%   without it the warm-start pool is used.
%
%   Name-value options:
%     BatchSize       - number of boxes planned together (paper: 400)  (20)
%     PalletW         - pallet size along x [m]                        (0.8)
%     PalletD         - pallet size along y [m]                        (1.2)
%     MaxPalletWeight - [kg]                                           (1000)
%     MaxPalletHeight - [m]                                            (0.8)
%     AllowRotation   - allow 90 deg rotation of boxes                 (true)
%     MinLayerDensity - layers below this density are discarded        (0.5)
%     Verbose         - print progress                                 (true)
%     Clearance       - collision block scale factor (1.0 = off)       (1.1)
%
%   plan fields:
%     results  - [ID pallet x y z w d h rot], one row per placed box, in
%                PLACEMENT order. (x,y,z) is the lower corner of the box in
%                the pallet frame (origin = pallet corner, z = 0 on the deck).
%     order    - row indices into data, in placement order
%     placedLL - load-bearing limit of each placed box [kg], same rows as results
%     loadOn   - load resting on each placed box [kg], same rows as results
%     rejected - IDs of boxes that can never be palletized
%     numPallets
%     rules, ruleWins    - placement rules and how many placed layers each produced
%     discardedLayers    - layers removed from the pool (density < MinLayerDensity)
%     rejectWeightHeight - layer refusals because of pallet weight or height
%     rejectSupport      - layer refusals because of vertical support (even after spacing)
%     rejectLoad         - layer refusals because of load bearing
%     spacedLayers       - layers made stable by SOCP spacing (section 3.2)
%     leftoverBoxes      - boxes placed by the extreme point heuristic
arguments
    data (:,8) double
    options.BatchSize (1,1) double = 30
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

n = options.BatchSize;
palletW = options.PalletW;
palletD = options.PalletD;
MAX_PALLET_WEIGHT = options.MaxPalletWeight;
MAX_PALLET_HEIGHT = options.MaxPalletHeight;
tol = 1e-9;

rules = {'BSSF', 'BLSF', 'BAF', 'BL'};   % MaxRects placement rules (Jylanki, 2010)
ruleWins = zeros(1, numel(rules));
discardedLayers = 0;
rejectWeightHeight = 0;
rejectSupport = 0;
rejectLoad = 0;
rejectReach = 0;
spacedLayers = 0;
leftoverBoxes = 0;

% Reproducible draws without changing the caller's random stream
prevRng = rng('default');
restoreRng = onCleanup(@() rng(prevRng)); %#ok<NASGU>

% Boxes in arrival (planogram) order
boxes = struct('ID', num2cell(data(:,1)), 'L', num2cell(data(:,2)), ...
               'W', num2cell(data(:,3)), 'H', num2cell(data(:,4)), ...
               'm', num2cell(data(:,5)), 'row', num2cell((1:size(data,1))'));

% Placement state (one row per placed box in every vector)
results  = zeros(0, 9);     % [ID pallet x y z w d h rot]
order    = zeros(0, 1);
placedLL = zeros(0, 1);     % load-bearing limit [kg]
placedM  = zeros(0, 1);     % mass [kg]
loadOn   = zeros(0, 1);     % load resting on the box [kg]
rejected = [];

palletID = 1;
current_pallet_height = 0;  % top of the last layer of the current pallet [m]
i = 1;

while i <= length(boxes)

    %% 1. Next batch of n boxes (section 3.4)
    batch = struct([]);
    while length(batch) < n && i <= length(boxes)
        box = boxes(i);
        i = i + 1;
        box.L_blk = options.Clearance * box.L;
        box.W_blk = options.Clearance * box.W;

        % Reject on arrival: collision block can never fit on the pallet
        if options.AllowRotation
            fitsFootprint = max(box.L_blk, box.W_blk) <= max(palletW, palletD) + tol && ...
                            min(box.L_blk, box.W_blk) <= min(palletW, palletD) + tol;
        else
            fitsFootprint = box.L_blk <= palletW + tol && box.W_blk <= palletD + tol;
        end
        if ~fitsFootprint || box.H > MAX_PALLET_HEIGHT + tol || box.m > MAX_PALLET_WEIGHT
            rejected(end+1) = box.ID; %#ok<AGROW>
            if options.Verbose
                fprintf('Box %d rejected on arrival (%.2f x %.2f x %.2f m, %.1f kg)\n', ...
                        box.ID, box.L, box.W, box.H, box.m);
            end
            continue;
        end

        box.area = box.L * box.W;
        box.density = box.m / (box.area * box.H);            % kg/m^3 = g/dm^3
        box.load_capacity = sampleLoadCapacity(box.density); % kg/m^2 (Table 3)
        box.load_limit = box.load_capacity * box.area;       % kg
        box.area_blk = box.L_blk * box.W_blk;

        if isempty(batch)
            batch = box;
        else
            batch(end+1) = box; %#ok<AGROW>
        end
    end
    if isempty(batch)
        break;   % only rejected boxes were left
    end

    % Each batch is a separate problem: start on an empty pallet
    if any(results(:, 2) == palletID)
        palletID = palletID + 1;
        current_pallet_height = 0;
    end
    firstPallet = palletID;

    %% 2. Groups by load-bearing limit (30 % rule, section 3.3)
    subgroups = {};
    [~, idxLL] = sort([batch.load_limit], 'descend');
    for k = idxLL
        placed = false;
        for g = 1:length(subgroups)
            group_avg = mean([batch(subgroups{g}).load_limit]);
            groupH = [batch(subgroups{g}).H, batch(k).H];
            if abs(batch(k).load_limit - group_avg) < 0.30 * group_avg && ...
               (max(groupH) - min(groupH)) <= 0.01 + tol
                subgroups{g}(end+1) = k;
                placed = true;
                break;
            end
        end
        if ~placed
            subgroups{end+1} = k; %#ok<AGROW>
        end
    end

    %% 3. Pool of layers (section 3.1), then sort (section 3.3)
    % 3a. Warm start: MaxRects layers, every group x every rule
    pool = generatePool(batch, subgroups, rules, palletW, palletD, ...
                        options.AllowRotation);
    nWarm = numel(pool);

    % 3b. Column generation: master (linprog) + pricing (intlinprog)
    if exist('intlinprog', 'file') == 2
        pool = columnGeneration(batch, pool, subgroups, palletW, palletD, ...
                                options.AllowRotation, options.Verbose);
    end
    nCG = numel(pool);

    % 3c. Bin-construction pool: < 50 % discarded, sorted, 3-layer limit
    [pool, nDisc] = finishPool(pool, numel(batch), options.MinLayerDensity);
    discardedLayers = discardedLayers + nDisc;
    if options.Verbose
        fprintf(['Batch of %d boxes, %d groups | warm start %d layers | after column ' ...
                 'generation %d | discarded (< %.0f %%) %d | final pool %d\n'], ...
                numel(batch), numel(subgroups), nWarm, nCG, ...
                100 * options.MinLayerDensity, nDisc, numel(pool));
    end

    %% 4. Build pallets from the pool (sections 3.2, 3.3, 3.4)
    isPlaced = false(1, numel(batch));
    while ~isempty(pool)
        layerPlaced = false;
        z = current_pallet_height;
        palletMass = sum(placedM(results(:, 2) == palletID));

        for c = 1:numel(pool)
            L = pool(c);

            % a. Pallet height and weight
            if z + L.h > MAX_PALLET_HEIGHT + tol || palletMass + L.m > MAX_PALLET_WEIGHT
                rejectWeightHeight = rejectWeightHeight + 1;
                continue;
            end

            % b. Vertical support: 70 % or 4 corners, SOCP spacing if needed (3.2)
            if z > tol
                isBelow = results(:, 2) == palletID & ...
                          abs(results(:, 5) + results(:, 8) - z) <= 0.01;
                sup = results(isBelow, [3 4 6 7]);
                if ~all(isReachable(L.pos, options))
                    rejectReach = rejectReach + 1;
                    continue;
                end
                if ~isLayerStable(L.pos, sup, z)
                    [newPos, ok] = spaceLayer(L.pos, sup, palletW, palletD, options.Clearance);
                    if ~all(isReachable(newPos, options))
                        rejectReach = rejectReach + 1;
                        continue;
                    end
                    if ok && isLayerStable(newPos, sup, z)
                        L.pos = newPos;
                        spacedLayers = spacedLayers + 1;
                    else
                        rejectSupport = rejectSupport + 1;
                        continue;
                    end
                end
            end

            % c. Load bearing with the graph update (section 3.3)
            loadNew = loadOn;
            for b = 1:numel(L.members)
                loadNew = addLoad(loadNew, results, L.pos(b, :), ...
                                  batch(L.members(b)).m, palletID, z);
            end
            if any(loadNew > placedLL + tol)
                rejectLoad = rejectLoad + 1;
                continue;
            end

            % d. Accept the layer
            loadOn = loadNew;              % BEFORE appending the new boxes
            for b = 1:numel(L.members)
                bx = batch(L.members(b));
                results(end+1, :) = [bx.ID, palletID, L.pos(b, 1), L.pos(b, 2), z, ...
                                     L.pos(b, 3), L.pos(b, 4), bx.H, L.rot(b)]; %#ok<AGROW>
                order(end+1, 1)    = bx.row;        %#ok<AGROW>
                placedLL(end+1, 1) = bx.load_limit; %#ok<AGROW>
                placedM(end+1, 1)  = bx.m;          %#ok<AGROW>
                loadOn(end+1, 1)   = 0;             %#ok<AGROW>
            end
            isPlaced(L.members) = true;
            current_pallet_height = z + L.h;
            ruleWins(L.rule) = ruleWins(L.rule) + 1;
            if options.Verbose
                fprintf('Pallet %d, z = %.2f m: %d boxes, density %.0f %%, rule %s\n', ...
                        palletID, z, numel(L.members), 100 * L.dens, rules{L.rule});
            end

            % e. Remove every layer sharing a box with the placed one (3.2)
            pool = pool(arrayfun(@(P) ~any(isPlaced(P.members)), pool));
            layerPlaced = true;
            break;   % pool changed: restart from the best remaining layer
        end

        if ~layerPlaced
            if z <= tol
                pool(1) = [];   % fails even on an empty pallet: can never be placed
            else
                % "When no more layers can be placed, a new pallet is started"
                palletID = palletID + 1;
                current_pallet_height = 0;
                if options.Verbose
                    disp('No layer can be placed -> new pallet');
                end
            end
        end
    end

    %% 5. Leftover boxes: extreme points, short/tall alternation (3.1, 3.4)
    left = find(~isPlaced);
    if ~isempty(left)
        [~, s] = sort([batch(left).H]);       % short ... tall
        left = left(s);
        alt = zeros(1, numel(left));
        lo = 1;  hi = numel(left);
        for k = 1:numel(left)                 % short, tall, short, tall, ...
            if mod(k, 2) == 1
                alt(k) = left(lo);  lo = lo + 1;
            else
                alt(k) = left(hi);  hi = hi - 1;
            end
        end

        for k = alt
            bx = batch(k);
            [p, pos, zb, rot, loadNew] = findExtremePoint(bx, results, placedLL, ...
                placedM, loadOn, firstPallet:palletID, palletW, palletD, ...
                MAX_PALLET_HEIGHT, MAX_PALLET_WEIGHT, options.AllowRotation, options);
            if isempty(p)                     % nowhere: new pallet, on the deck
                palletID = palletID + 1;
                current_pallet_height = 0;
                [p, pos, zb, rot, loadNew] = findExtremePoint(bx, results, placedLL, ...
                    placedM, loadOn, palletID, palletW, palletD, ...
                    MAX_PALLET_HEIGHT, MAX_PALLET_WEIGHT, options.AllowRotation, options);
            end
            if isempty(p)
                rejected(end+1) = bx.ID; %#ok<AGROW>
                if options.Verbose
                    fprintf('Box %d rejected: no reachable position\n', bx.ID);
                end
                continue;
            end
            loadOn = loadNew;
            results(end+1, :) = [bx.ID, p, pos(1), pos(2), zb, pos(3), pos(4), bx.H, rot]; %#ok<AGROW>
            order(end+1, 1)    = bx.row;        %#ok<AGROW>
            placedLL(end+1, 1) = bx.load_limit; %#ok<AGROW>
            placedM(end+1, 1)  = bx.m;          %#ok<AGROW>
            loadOn(end+1, 1)   = 0;             %#ok<AGROW>
            leftoverBoxes = leftoverBoxes + 1;
            if p == palletID
                current_pallet_height = max(current_pallet_height, zb + bx.H);
            end
            if options.Verbose
                fprintf('Leftover box %d -> pallet %d at (%.2f, %.2f, %.2f)\n', ...
                        bx.ID, p, pos(1), pos(2), zb);
            end
        end
    end
end

plan.results = results;
plan.order = order;
plan.placedLL = placedLL;
plan.loadOn = loadOn;
plan.rejected = rejected;
if isempty(results)
    plan.numPallets = 0;
else
    plan.numPallets = max(results(:, 2));
end
plan.palletW = palletW;
plan.palletD = palletD;
plan.rules = rules;
plan.ruleWins = ruleWins;
plan.discardedLayers = discardedLayers;
plan.rejectWeightHeight = rejectWeightHeight;
plan.rejectSupport = rejectSupport;
plan.rejectLoad = rejectLoad;
plan.rejectReach = rejectReach;
plan.spacedLayers = spacedLayers;
plan.leftoverBoxes = leftoverBoxes;
poses = palletToWorld(plan.results, [-0.4 0.1], [-1 -1], 0.144);
writematrix(poses, "place_poses.csv");
fprintf('number of boxes rejected because it cannot reach: %d\n', plan.rejectReach);
end






































