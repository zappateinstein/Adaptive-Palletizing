function [goalLoc, placeYaw, foot] = exampleHelperPalletArrangement(id,palletDim,palletLoc,boxDim,pallet2Dim,pallet2Loc)
%EXAMPLEHELPERPALLETARRANGEMENT computes the position of the current box on the
% pallet based on its location in the palletizing pattern.
%   goalLoc is the box CENTER in the Simulink world frame (1x3).
%   id is the 0-based box id, palletDim/palletLoc the pallet bounding box
%   size and center, boxDim [L W H].
%
%   The pattern comes from the adaptive palletizing algorithm
%   (computePalletPlan), stored by the model's InitFcn in the base
%   workspace variable palletPlacement = [x y z w d h], one row per box id:
%   lower corner in the pallet frame (origin at the pallet's min-x/min-y
%   corner, z = 0 on the deck) plus footprint and height.
%   If no plan is available for this id, a simple grid pattern is used.

%#codegen
coder.extrinsic('evalin');

placement = zeros(0,8);   % [x y z w d h rot] = plan.results(:,3:9)
coder.varsize('placement',[130 8],[1 0]);
hasPlan = false;
hasPlan = evalin('base','exist(''palletPlacement'',''var'') == 1');
placeYaw = 0; foot = boxDim(1:2);
if hasPlan
    placement = evalin('base','palletPlacement');
end

goalLoc = zeros(1,3);
k = double(id) + 1;
if hasPlan && k >= 1 && k <= size(placement,1)
    p = placement(k,:);   % [x y z w d h rot]
    station = mod(p(8)-1, 2) + 1;
    zoneDepth = 0.6;
    if station == 1
       goalLoc(1) = palletLoc(1) - palletDim(1)/2 - p(1) - p(4)/2 + zoneDepth;
       goalLoc(2) = palletLoc(2) - palletDim(2)/2 + p(2) + p(5)/2;
       foot = [p(4) p(5)];
       placeYaw = p(7)*pi/2;
    elseif station == 2
       goalLoc(1) = pallet2Loc(1) - pallet2Dim(1)/2 + p(2) + p(5)/2;
       goalLoc(2) = pallet2Loc(2) - pallet2Dim(2)/2 - p(1) - p(4)/2 + zoneDepth;
       foot = [p(5) p(4)];
       placeYaw = p(7)*pi/2 + pi/2;
    end
    goalLoc(3) = palletLoc(3) + palletDim(3)/2 + p(3) + p(6)/2;
else
    goalLoc = gridArrangement(id,palletDim,palletLoc,boxDim);
end
placeYaw = mod(placeYaw, pi);
end

function goalLoc = gridArrangement(id,palletDim,palletLoc,boxDim)
% Fallback: regular grid of identical boxes (original example pattern)
boxDimX = 1.1*boxDim(1); % expand footprint slightly to prevent collisions
boxDimY = 1.1*boxDim(2);
boxDimZ = boxDim(3);

nRows = floor(palletDim(1)/boxDimX);
nCols = floor(palletDim(2)/boxDimY);

cornerLocation = [palletLoc(1) + palletDim(1)/2, ...
                  palletLoc(2) + palletDim(2)/2, ...
                  palletLoc(3) + palletDim(3)/2];

nBoxesPerLayer = nRows*nCols;
layerID = ceil((double(id)+1)/nBoxesPerLayer);
idInLayer = (double(id)+1) - nBoxesPerLayer*(layerID - 1);

rowID = ceil(idInLayer/nCols);
colID = mod(idInLayer-1,nCols)+1;

goalLoc = zeros(1,3);
goalLoc(1) = cornerLocation(1) - (rowID-1)*boxDimX - boxDimX/2;
goalLoc(2) = cornerLocation(2) - (colID-1)*boxDimY - boxDimY/2;
goalLoc(3) = cornerLocation(3) + (layerID-1)*boxDimZ + boxDimZ/2;
end
