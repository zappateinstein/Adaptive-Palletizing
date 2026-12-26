function [data, palletPlacement, plan, arrival, pickList, planRejected] = exampleHelperLoadPalletPlan(boxFile)
%EXAMPLEHELPERLOADPALLETPLAN Read the box list and plan the pallet for Simulink
%
% [data, palletPlacement, plan] = exampleHelperLoadPalletPlan('boxes.xlsx')
% runs semionlinePalletizing using a limited conveyor buffer.
%
% data - box rows [ID L W H m X Y Z] reordered into PLACEMENT order
% palletPlacement - [x y z w d h] per row of data
%
% The cobot places every box with the same gripper yaw, so a box the
% plan rotates by 90 degrees is spawned already rotated.

raw = readmatrix(boxFile);

% Generate the random conveyor arrival order
seed = 1;
arrival = generateArrival(raw, seed);

% Run the semi-online planner with a limited buffer
C = 12;
maxSlotBox = [0.43 0.30];
fits = arrival(:,2) <= maxSlotBox(1) & arrival(:,3) <= maxSlotBox(2);
plan = semionlinePalletizing(arrival(fits,:), BufferSize=C, ...
        PalletW=0.6, PalletD=0.8, MaxPalletHeight=0.8, Verbose=false);
pickList     = plan.results(:,1);   % box IDs in placement order
planRejected = plan.rejected;       % IDs the planner refused
[~, rows] = ismember(plan.results(:,1), raw(:,1));
if ~isempty(plan.rejected)
    warning('exampleHelperLoadPalletPlan:rejected', ...
        'Box(es) rejected and not simulated: %s', mat2str(plan.rejected));
end

data = raw(rows, :);
palletPlacement = [plan.results(:,3:9) plan.results(:,2)];
if plan.numPallets > 2
    warning('exampleHelperLoadPalletPlan:pallets', ...
        'Plan uses %d pallets, only 2 stations', plan.numPallets);
end
end