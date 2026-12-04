%% Pallet Loading Problem - Gzara, Elhedhli & Yildiz (2020), EJOR 287
% Layer pool (MaxRects) + 30 % load-bearing groups + vertical support +
% load-bearing graph + extreme points for leftover boxes.
% The algorithm is in computePalletPlan.m.

clear; clc;

% Pallet parameters
palletW = 0.8;              % m, along x
palletD = 1.2;              % m, along y
MAX_PALLET_WEIGHT = 1000;   % kg
MAX_PALLET_HEIGHT = 0.8;    % m

% Boxes [ID L W H m X_start Y_start Z_start]
boxes = readmatrix("boxes2.xlsx");

plan = computePalletPlan(boxes, BatchSize=30, PalletW=palletW, PalletD=palletD, ...
    MaxPalletWeight=MAX_PALLET_WEIGHT, MaxPalletHeight=MAX_PALLET_HEIGHT);
results  = plan.results;    % [ID pallet x y z w d h rot]
rejected = plan.rejected;
palletID = plan.numPallets;
nBoxes   = size(boxes, 1);

%% Algorithm counters
fprintf('\n--- Plan statistics ---\n');
fprintf('Pallets                      : %d\n', plan.numPallets);
fprintf('Layers discarded (< 50 %%)    : %d\n', plan.discardedLayers);
fprintf('Layer refusals weight/height : %d\n', plan.rejectWeightHeight);
fprintf('Layer refusals support       : %d\n', plan.rejectSupport);
fprintf('Layer refusals load bearing  : %d\n', plan.rejectLoad);
fprintf('Layers spaced by SOCP        : %d\n', plan.spacedLayers);
fprintf('Leftover boxes (extreme pts) : %d\n', plan.leftoverBoxes);
for r = 1:numel(plan.rules)
    fprintf('Layers placed with %-4s      : %d\n', plan.rules{r}, plan.ruleWins(r));
end

%% Checks
nOk = numel(unique(results(:, 1)));
tolc = 1e-9;

% Inside the pallet and below the height limit
outOfBounds = sum(results(:,3) + results(:,6) > palletW + tolc | ...
                  results(:,4) + results(:,7) > palletD + tolc | ...
                  results(:,5) + results(:,8) > MAX_PALLET_HEIGHT + tolc);

% 3D overlaps (leftover boxes can be at any height)
overlaps = 0;
for a = 1:size(results, 1)
    for b = a+1:size(results, 1)
        A = results(a, :);  B = results(b, :);
        if A(2) == B(2) && ...
           A(3) < B(3) + B(6) - tolc && B(3) < A(3) + A(6) - tolc && ...
           A(4) < B(4) + B(7) - tolc && B(4) < A(4) + A(7) - tolc && ...
           A(5) < B(5) + B(8) - tolc && B(5) < A(5) + A(8) - tolc
            overlaps = overlaps + 1;
        end
    end
end

% Vertical support (70 % or 4 corners) for every box above the deck
unsupported = 0;
for a = 1:size(results, 1)
    if results(a, 5) > tolc
        isBelow = results(:, 2) == results(a, 2) & ...
                  abs(results(:, 5) + results(:, 8) - results(a, 5)) <= 0.01;
        if ~checkSupport(results(a, [3 4 6 7]), results(isBelow, [3 4 6 7]))
            unsupported = unsupported + 1;
        end
    end
end

% Load bearing and pallet weight
overloaded = sum(plan.loadOn > plan.placedLL + tolc);

fprintf('\n%d/%d boxes placed on %d pallet(s) | %d rejected | %d overlap(s) | %d out of bounds\n', ...
        nOk, nBoxes, palletID, numel(rejected), overlaps, outOfBounds);
fprintf('%d unsupported box(es) | %d overloaded box(es)\n', unsupported, overloaded);
if ~isempty(rejected)
    fprintf('Rejected boxes: %s\n', mat2str(rejected));
end

%% 3D visualisation of all pallets
if isempty(results)
    warning('No box to display.');
else
    figure('Name', 'Pallet Loading Problem - 3D view', ...
           'Color', 'w', 'Position', [100 100 1300 750]);
    hold on;  grid on;  axis equal;  view(35, 25);  rotate3d on;
    xlabel('X (m)');  ylabel('Y (m)');  zlabel('Z (m)');
    title('Pallets - Gzara et al. (2020) layer method');

    palletThickness = 0.144;  % m
    palletSpacing = 0.5;      % m
    showBoxIDs = true;
    numPallets = max(results(:, 2));
    layerColors = lines(12);

    for p = 1:numPallets
        offsetX = (p-1) * (palletW + palletSpacing);
        drawBox3D(offsetX, 0, 0, palletW, palletD, palletThickness, ...
                  [0.55 0.35 0.18], 0.65);

        palletBoxes = results(results(:, 2) == p, :);
        layerHeights = unique(palletBoxes(:, 5), 'sorted');

        for j = 1:size(palletBoxes, 1)
            x = palletBoxes(j, 3) + offsetX;
            y = palletBoxes(j, 4);
            z = palletBoxes(j, 5) + palletThickness;
            w = palletBoxes(j, 6);  d = palletBoxes(j, 7);  h = palletBoxes(j, 8);
            [~, layerID] = min(abs(layerHeights - palletBoxes(j, 5)));
            color = layerColors(mod(layerID-1, size(layerColors, 1)) + 1, :);
            drawBox3D(x, y, z, w, d, h, color, 0.85);
            if showBoxIDs
                text(x+w/2, y+d/2, z+h+0.005, sprintf('%d', palletBoxes(j, 1)), ...
                     'FontSize', 7, 'HorizontalAlignment', 'center', 'Color', 'k');
            end
        end

        text(offsetX + palletW/2, palletD/2, -0.10, sprintf('Pallet %d', p), ...
             'FontSize', 12, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
        fprintf('Pallet %d: %d boxes, %d levels\n', ...
                p, size(palletBoxes, 1), numel(layerHeights));
    end

    xlim([-0.2, numPallets*(palletW+palletSpacing)]);
    ylim([-0.2, palletD+0.2]);
    zlim([-0.15, palletThickness+MAX_PALLET_HEIGHT+0.2]);
    hold off;
end

%% ===================== Local functions =====================

function ok = checkSupport(pos, supporters)
% Same rule as isBoxStable in computePalletPlan: >= 70 % of the base or 4 corners
tol = 1e-9;
corners = [pos(1) pos(2); pos(1)+pos(3) pos(2); ...
           pos(1) pos(2)+pos(4); pos(1)+pos(3) pos(2)+pos(4)];
cornerOK = false(4, 1);
area = 0;
for j = 1:size(supporters, 1)
    b = supporters(j, :);
    area = area + max(0, min(pos(1)+pos(3), b(1)+b(3)) - max(pos(1), b(1))) * ...
                  max(0, min(pos(2)+pos(4), b(2)+b(4)) - max(pos(2), b(2)));
    inX = corners(:,1) >= b(1)-tol & corners(:,1) <= b(1)+b(3)+tol;
    inY = corners(:,2) >= b(2)-tol & corners(:,2) <= b(2)+b(4)+tol;
    cornerOK = cornerOK | (inX & inY);
end
ok = area / (pos(3)*pos(4)) >= 0.7 - 1e-6 || all(cornerOK);
end

function drawBox3D(x, y, z, w, d, h, color, transparency)
% Draw a box with lower corner (x,y,z) and size w x d x h
vertices = [x y z; x+w y z; x+w y+d z; x y+d z; ...
            x y z+h; x+w y z+h; x+w y+d z+h; x y+d z+h];
faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch('Vertices', vertices, 'Faces', faces, 'FaceColor', color, ...
      'FaceAlpha', transparency, 'EdgeColor', [0.2 0.2 0.2], 'LineWidth', 0.6);
end