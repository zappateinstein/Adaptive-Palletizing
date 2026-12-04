function [data, palletPlacement, plan] = exampleHelperLoadPalletPlan(boxFile)
%EXAMPLEHELPERLOADPALLETPLAN Read the box list and plan the pallet for Simulink
%   [data, palletPlacement] = exampleHelperLoadPalletPlan('boxes.xlsx') runs
%   computePalletPlan on the boxes and returns:
%     data            - box rows [ID L W H m X Y Z] reordered into PLACEMENT
%                       order, so Simulink box id k (0-based) is data(k+1,:)
%     palletPlacement - [x y z w d h] per row of data: lower corner of the
%                       box in the pallet frame and its footprint/height
%
%   The cobot places every box with the same gripper yaw, so a box the
%   plan rotates by 90 deg is spawned already rotated: its L and W columns
%   in data are set to the plan footprint (w along x, d along y).
%   The scene has a single pallet, so only pallet 1 is simulated.

raw = readmatrix(boxFile);
plan = computePalletPlan(raw, AllowRotation=true);

onFirst = plan.results(:,2) == 1;
if ~all(onFirst)
    warning('exampleHelperLoadPalletPlan:extraPallets', ...
        '%d box(es) need a second pallet and are not simulated: %s', ...
        nnz(~onFirst), mat2str(plan.results(~onFirst,1)'));
end
if ~isempty(plan.rejected)
    warning('exampleHelperLoadPalletPlan:rejected', ...
        'Box(es) rejected and not simulated: %s', mat2str(plan.rejected));
end

%data = raw(plan.order(onFirst), :);
%palletPlacement = plan.results(onFirst, 3:9);
idx = find(onFirst);
R = plan.results(idx, :);
dist = hypot(-0.4 - (R(:,3) + R(:,6)/2), 0.1 - (R(:,4) + R(:,7)/2));
[~, s] = sortrows([round(R(:,5), 3), -dist]);
idx = idx(s);
data = raw(plan.order(idx), :);
palletPlacement = plan.results(idx, 3:9);
% Spawn each box with the footprint the plan uses (handles rotated boxes)
data(:, 2:3) = palletPlacement(:, 4:5);
end
