function collisionArraySubset = exampleHelperGetCollisionEnvironment(ID,graspState,boxDim,boxPosition,maxNumOfBoxes,baseLoc,baseDim,benchDim,benchLoc,palletDim,palletLoc,tableBLoc,tableBDim,pallet2Loc,pallet2Dim)
%exampleHelperGetCollisionEnvironment Set up the collision environment for the planner

%   Copyright 2024 The MathWorks, Inc.
boxPosition = reshape(double(boxPosition),1,3);   % force row-vector shape
boxDim      = reshape(double(boxDim),1,3);        % same safeguard for boxDim
persistent collisionArray
coder.varsize('collisionArray',[1,130]);

% NEW: remember each box's OWN dimensions, indexed by box id, so a
% previously-placed box's position is never recomputed using a
% DIFFERENT (current) box's dimensions.
persistent boxDimHistory
coder.varsize('boxDimHistory',[130,3]);
if isempty(boxDimHistory)
    boxDimHistory = zeros(130,3);
end
boxDimHistory(ID+1,:) = boxDim;   % record the current box's own dims

% Initialize the collision environment with the existing actors
if isempty(collisionArray)
    
    collisionArray = cell(1,0);
    
    % Initialize a cell array of collisionBoxes placed away from the robot
    for i=coder.unroll(1:130)
        if i<=maxNumOfBoxes+5
        % In the initialization loop:
        collisionArray{end+1} = collisionBox(boxDim(1),boxDim(2),boxDim(3),Pose=trvec2tform([3,3,0]));
        end
    end

    % Update the first three collision boxes with information from the
    % existing collision environment
    
    % Update the collisionBox for the bench
    collisionArray{1}.X = baseDim(1);
    collisionArray{1}.Y = baseDim(2);
    collisionArray{1}.Z = baseDim(3);
    collisionArray{1}.Pose = trvec2tform(baseLoc);

    collisionArray{2}.X = benchDim(1);
    collisionArray{2}.Y = benchDim(2);
    collisionArray{2}.Z = benchDim(3);
    collisionArray{2}.Pose = trvec2tform(benchLoc);

    % Update the collisionBox for the pallet
    collisionArray{3}.X = palletDim(1);
    collisionArray{3}.Y = palletDim(2);
    collisionArray{3}.Z = palletDim(3);
    collisionArray{3}.Pose = trvec2tform(palletLoc);

    collisionArray{4}.X = tableBDim(1);
    collisionArray{4}.Y = tableBDim(2);
    collisionArray{4}.Z = tableBDim(3);
    collisionArray{4}.Pose = trvec2tform(tableBLoc);

    collisionArray{5}.X = pallet2Dim(1);
    collisionArray{5}.Y = pallet2Dim(2);
    collisionArray{5}.Z = pallet2Dim(3);
    collisionArray{5}.Pose = trvec2tform(pallet2Loc);
    
    % Update the collisionBox for box0
    % Updating box slot 4:
    collisionArray{6}.X = boxDim(1);
    collisionArray{6}.Y = boxDim(2);
    collisionArray{6}.Z = boxDim(3);
    collisionArray{6}.Pose = trvec2tform(boxPosition);
end

% After the box has been dropped off update the position of the dropped
% box and the spawned box

% As boxes are spawned, update the properties of the next collisionBox
if graspState == false
    % New box is spawned when the old box is dropped off i.e. when the graspState is false
    if ID < maxNumOfBoxes
        collisionArray{ID+6}.X = boxDim(1);
        collisionArray{ID+6}.Y = boxDim(2);
        collisionArray{ID+6}.Z = boxDim(3);
        collisionArray{ID+6}.Pose = trvec2tform(boxPosition);
    end
    % Simultaneously update the position of the dropped box
    % (There is no dropped box at the first time step)
    if ID>=1
        % FIXED: use box (ID-1)'s OWN recorded dimensions, not the
        % current box's dimensions, so its collision-checking position
        % doesn't silently drift whenever box sizes vary between calls.
        prevBoxDim = boxDimHistory(ID,:);   % box (ID-1) -> index ID (1-based, since ID starts at 0)
        [droppedBoxPoseUpdate, ~, foot] = exampleHelperPalletArrangement(ID-1,palletDim,palletLoc,prevBoxDim,pallet2Dim,pallet2Loc);
        collisionArray{ID+5}.X = foot(1);
        collisionArray{ID+5}.Y = foot(2);
        collisionArray{ID+5}.Z = prevBoxDim(3);
        collisionArray{ID+5}.Pose = trvec2tform(droppedBoxPoseUpdate);
    end
end

% If the robot is holding the current box, the box is attached to the robot
% tree and temporarily removed from the environment
if graspState == true
    if ID < maxNumOfBoxes
        collisionArray{ID+6}.Pose = trvec2tform([3,3,0]);
    end
end

% Trim the unused boxes
collisionArraySubset = cell(1,0);
for i=coder.unroll(1:130)
    if i <= min(ID+6, maxNumOfBoxes+5)   % never read past the last box slot
        collisionArraySubset{end+1} = collisionArray{i};
    end
end

end