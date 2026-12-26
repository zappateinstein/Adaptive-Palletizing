function [fixedDimInterpPlan,numComputedSamples] = exampleHelperManipulatorRRT(graspState, startConfig,goalConfig,ID,boxPosition, boxDim, boxWeight, maxNumOfBoxes)
%EXAMPLEHELPERMANIPULATORRRT This helper sets up the collision environment
% and uses manipulatorRRT for collision-free planning
%
%
coder.extrinsic("exampleHelperGetInitActorProp")
persistent baseLoc baseDim benchLoc benchDim palletDim palletLoc tableBLoc tableBDim pallet2Loc pallet2Dim
if isempty(palletDim)
    baseLoc = zeros(1,3);
    baseDim = zeros(1,3);
    benchLoc = zeros(1,3);
    benchDim = zeros(1,3);
    palletLoc = zeros(1,3);
    palletDim = zeros(1,3);
    tableBLoc = zeros(1,3);
    tableBDim = zeros(1,3);
    pallet2Loc = zeros(1,3);
    pallet2Dim = zeros(1,3);
    [baseLoc,baseDim,benchLoc,benchDim,palletLoc,palletDim, tableBLoc,tableBDim,pallet2Loc, pallet2Dim] = exampleHelperGetInitActorProp();
end
NUMDOF = 6;
NUMPATHSAMPLES = 200;
% Robot base sits on top of the scene's pedestal (collBase) + 1 cm, so this
% works for both the 0.5 m (original) and 0.7 m pedestal scenes.
robot = exampleHelperSetUpCobot(baseLoc(3) + baseDim(3)/2 + 0.01);
% Attach the Box to the end-effector if the grasp is active
dGripperGap = 0.11;
CLEAR = 1.0;
if graspState == true
    boxCenter = rigidBody('boxCenter','MaxNumCollisions',1);
    boxCenterJnt = rigidBodyJoint('boxCenterJoint','fixed');
    setFixedTransform(boxCenterJnt,trvec2tform([0 0 0])); % Overlap with current end-effector
    boxCenter.Joint = boxCenterJnt;
    L = boxDim(1);
    W = boxDim(2);
    H = boxDim(3);
    d = dGripperGap + (H/2);
    clearance = 0.01;
    % Slightly SMALLER than the real box (not 1.1x larger): the pallet plan
    % packs boxes edge to edge, so an inflated held box always overlaps its
    % neighbour at the goal pose and the goal config is rejected.
    cBox = collisionBox(CLEAR*L, H, CLEAR*W);
    %maxLateralOffset = 0.15;  % meters — cap so offset can't grow unbounded with width
    %lateralOffset = min(W/2 + 0.1, maxLateralOffset);
    cBox.Pose = trvec2tform([0 -(d - clearance) 0]);
    addCollision(boxCenter,cBox);
    m = double(boxWeight);
    boxCenter.Mass = m;
    boxCenter.CenterOfMass = [0 -d 0];        % matches the collision box offset
    Ic = [m/12*(W^2+H^2), m/12*(L^2+W^2), m/12*(L^2+H^2)]; % solid-box inertia
    boxCenter.Inertia = [Ic(1) + m * d^2, Ic(2), Ic(3) + m * d^2, 0, 0, 0];
 
    addBody(robot,boxCenter,'4cup_assembly')
end
data = evalin('base', 'data');
hMax = max(data(:,4));
benchbox = collisionBox(benchDim(1), benchDim(2), hMax);
benchbox.Pose = trvec2tform([benchLoc(1) benchLoc(2) (0.50 + hMax/2)]);
tableBbox = collisionBox(tableBDim(1), tableBDim(2), hMax);
tableBbox.Pose = trvec2tform([tableBLoc(1) tableBLoc(2) (0.50 + hMax/2)]);
% Extract the updated collision environment for the planner
collisionEnv = exampleHelperGetCollisionEnvironment(ID,graspState,boxDim,boxPosition,maxNumOfBoxes,baseLoc,baseDim,benchDim,...
                                                    benchLoc,palletDim,palletLoc,tableBLoc,tableBDim,pallet2Loc, pallet2Dim);
% Setup the planner
planner = manipulatorRRT(robot,[collisionEnv {benchbox tableBbox}]);

planner.IgnoreSelfCollision = false;
planner.SkippedSelfCollisions = "Parent";
planner.MaxConnectionDistance = 0.3;
planner.ValidationDistance = 0.01;

% For repeatable results, seed the random number generator and store
% the current seed value.
prevseed = rng(0);

% Plan and interpolate.

% DIAGNOSTIC: if start or goal is in self- or world-collision, record what
% collides (saved to base workspace as rrtFailure) before the planner errors out.
% checkCollision orders sepDist rows/cols as robot.BodyNames first, base LAST,
% then (world check) one column per collisionEnv object.
names = [robot.BodyNames {robot.BaseName}];
N = robot.NumBodies;
envNames = cell(1,numel(collisionEnv));
envNames(1:min(3,end)) = {'pedestal(collBase)','bench(collBench)','pallet(collPallet)'};
for e = 4:numel(collisionEnv), envNames{e} = sprintf('box%d', e-4); end
cfgs = {startConfig(:)', goalConfig(:)'}; tags = {'start','goal'};
for c = 1:2
    if any(~isfinite(cfgs{c}))
        info = struct('which',tags{c},'ID',double(ID),'graspState',logical(graspState), ...
            'kind','NaN/Inf config from IK', ...
            'startConfigDeg',rad2deg(startConfig(:)'),'goalConfigDeg',rad2deg(goalConfig(:)'), ...
            'boxPosition',double(boxPosition(:)'),'boxDim',double(boxDim(:)'),'boxWeight',double(boxWeight));
        assignin('base','rrtFailure',info);
        error('PalletDiag:nanConfig', ...
            'Box ID %d, graspState=%d: %s config from the IK block contains NaN/Inf ([%s] deg). Details in base variable rrtFailure.', ...
            info.ID, info.graspState, tags{c}, num2str(rad2deg(cfgs{c}),4));
    end
end
for c = 1:2
    [isColl, sepDist] = checkCollision(robot, cfgs{c}, collisionEnv, ...
        SkippedSelfCollisions="parent", Exhaustive="on");
    if any(isColl)
        pairs = {};
        [r,k] = find(isnan(sepDist(:,1:N+1)));          % robot <-> robot
        for p = 1:numel(r)
            if r(p) < k(p), pairs{end+1} = sprintf('%s <-> %s', names{r(p)}, names{k(p)}); end %#ok<AGROW>
        end
        [r,k] = find(isnan(sepDist(:,N+2:end)));        % robot <-> world
        for p = 1:numel(r)
            pairs{end+1} = sprintf('%s <-> %s @[%s]', names{r(p)}, envNames{k(p)}, ...
                num2str(tform2trvec(collisionEnv{k(p)}.Pose),3)); %#ok<AGROW>
        end
        kinds = {'self','world'};
        info = struct('which',tags{c},'ID',double(ID),'graspState',logical(graspState), ...
            'kind',strjoin(kinds(logical(isColl)),'+'), ...
            'startConfigDeg',rad2deg(startConfig(:)'),'goalConfigDeg',rad2deg(goalConfig(:)'), ...
            'eePos',tform2trvec(getTransform(robot,cfgs{c},'4cup_assembly')),'collidingPairs',{pairs});
        assignin('base','rrtFailure',info);
        error('PalletDiag:collision', ...
            'Box ID %d, graspState=%d: %s config in %s collision (%s). Details in base variable rrtFailure.', ...
            info.ID, info.graspState, tags{c}, info.kind, strjoin(pairs, '; '));
    end
end

%[planOut, ~] = planner.plan(startConfig(:)',goalConfig(:)');
planner.MaxIterations = 150;
SAFE_CLEARANCE = 0.12;
BUFFER_CLEAR_Z = 0.55 + hMax;
stackTop = 0;
Tgoal = getTransform(robot, goalConfig(:)', '4cup_assembly');
for e = 4:numel(collisionEnv)
    cE = tform2trvec(collisionEnv{e}.Pose);
    if all(abs(cE(1:2) - [3 3]) < 0.25)
        continue;
    end
     pG = tform2trvec(Tgoal);
     halfHeld = max(boxDim(1:2))/2 * CLEAR;
     if all(abs(cE(1:2) - pG(1:2)) < [collisionEnv{e}.X collisionEnv{e}.Y]/2 + halfHeld + 0.05)
          stackTop = max(stackTop, cE(3) + collisionEnv{e}.Z/2);
    end
end
%show(collisionEnv)
% Start the straight-down descent ABOVE every placed box next to the goal,
% so RRT never has to steer the held box into a narrow slot (very slow).
APPROACH_HEIGHT = 0;
if graspState == true
    pGoal     = tform2trvec(Tgoal);
    boxBottom = pGoal(3) - dGripperGap - H;     % bottom of the held box at the goal
    APPROACH_HEIGHT = max([SAFE_CLEARANCE, stackTop + SAFE_CLEARANCE - boxBottom, BUFFER_CLEAR_Z - boxBottom]);
end
if graspState == false
    APPROACH_HEIGHT = max(0, BUFFER_CLEAR_Z - Tgoal(3,4) + dGripperGap);
end
N_DESCENT = max(10, ceil(APPROACH_HEIGHT/0.02));
ik = inverseKinematics(RigidBodyTree = robot);
heights = APPROACH_HEIGHT * (N_DESCENT:-1:0)/N_DESCENT;
descent = zeros(N_DESCENT + 1, NUMDOF);
descent(end, :) = goalConfig(:)';
for k = N_DESCENT:-1:1
    T = trvec2tform([0 0 heights(k)]) * Tgoal;
    [qk, ikinfo] = ik('4cup_assembly', T, ones(1,6), descent(k+1,:));
    if ~strcmp(ikinfo.Status, 'success') || max(abs(qk - descent(k+1,:))) > 0.2
        error('PalletDiag:descent', ...
            'Box ID %d, graspState=%d: descent IK failed at height %.3f m.', ...
            double(ID), double(graspState), heights(k));
    end
    if any(checkCollision(robot, qk, collisionEnv, SkippedSelfCollisions = "parent"))
        error('PalletDiag:descent', 'Box ID %d, graspState = %d: approach config %.2f m above goal is in collision', ...
               double(ID), double(graspState), heights(k));
    end
    descent(k,:) = qk;
end

Tstart = getTransform(robot, startConfig(:)', '4cup_assembly');
pstart = tform2trvec(Tstart);
if graspState == true
   lowest = pstart(3) - dGripperGap - H;
else
   lowest = pstart(3) - dGripperGap;
end
retreat = startConfig(:)';
if graspState == true
    RETREAT_HEIGHT = max(0, BUFFER_CLEAR_Z - lowest);
else
    RETREAT_HEIGHT = max(0, stackTop + SAFE_CLEARANCE - lowest);
end
N_RETREAT = 0;
if RETREAT_HEIGHT > 0
    N_RETREAT = max(10, ceil(RETREAT_HEIGHT/0.02));
end
retreat = startConfig(:)';
if N_RETREAT > 0
    retreat = zeros(N_RETREAT + 1, NUMDOF);
    retreat(1,:) = startConfig(:)';
    for k = 2:1:N_RETREAT+1
        T = trvec2tform([0 0 RETREAT_HEIGHT*(k-1)/N_RETREAT]) * Tstart;
        [qk, ikinfo] = ik('4cup_assembly', T, ones(1,6), retreat(k-1,:));
        if ~strcmp(ikinfo.Status,'success') || any(checkCollision(robot,qk,collisionEnv,SkippedSelfCollisions="parent"))
            error('PalletDiag:retreat','Box ID %d, graspState=%d: retreat IK failed or collided.',double(ID),double(graspState));
        end
        retreat(k,:) = qk;
    end
end

MAX_ATTEMPTS = 3;
badSample = -1;                      % -1: no path found yet, 0: path is clean
for attempt = 1:MAX_ATTEMPTS
    rng(attempt - 1);                % different, still repeatable, tree each attempt
    [planOut, solnInfo] = planner.plan(retreat(end,:), descent(1,:));
    if ~solnInfo.IsPathFound, continue; end
    shortenedPlan = planner.shorten(planOut, 5);
    numOfInterp = floor((NUMPATHSAMPLES - size(shortenedPlan,1) - N_DESCENT - N_RETREAT)/(size(shortenedPlan,1)-1));
    interpolatedPlan = [retreat(1:end-1,:); planner.interpolate(shortenedPlan,numOfInterp); descent(2:end,:)];
    badSample = 0;
    for k = 1:size(interpolatedPlan,1)
        if any(checkCollision(robot, interpolatedPlan(k,:), collisionEnv, SkippedSelfCollisions="parent"))
            badSample = k; break
        end
    end
    if badSample == 0, break; end    % clean path -> done
end
if badSample == -1
    error('PalletDiag:noPath', 'Box ID %d, graspState = %d: RRT found no path in %d attempts', ...
          double(ID), double(graspState), MAX_ATTEMPTS);
elseif badSample > 0
    % Record what collides so it can be inspected (same format as the start/goal check)
    q = interpolatedPlan(badSample,:);
    [~, sepDist] = checkCollision(robot, q, collisionEnv, SkippedSelfCollisions="parent", Exhaustive="on");
    pairs = {};
    [r,c] = find(isnan(sepDist(:,1:N+1)));
    for p = 1:numel(r), if r(p) < c(p), pairs{end+1} = sprintf('%s <-> %s', names{r(p)}, names{c(p)}); end, end %#ok<AGROW>
    [r,c] = find(isnan(sepDist(:,N+2:end)));
    for p = 1:numel(r), pairs{end+1} = sprintf('%s <-> %s', names{r(p)}, envNames{c(p)}); end %#ok<AGROW>
    assignin('base','rrtFailure', struct('which','path','ID',double(ID),'graspState',logical(graspState), ...
        'sample',badSample,'configDeg',rad2deg(q),'startConfigDeg',rad2deg(startConfig(:)'), ...
        'goalConfigDeg',rad2deg(goalConfig(:)'),'collidingPairs',{pairs}));
    error('PalletDiag:pathCheck', 'Box ID %d, graspState=%d: sample %d collides after %d attempts (%s). Details in base variable rrtFailure.', ...
          double(ID), double(graspState), badSample, MAX_ATTEMPTS, strjoin(pairs,'; '));
end
numComputedSamples = size(interpolatedPlan,1);

for k = 1:numComputedSamples
    if any(checkCollision(robot, interpolatedPlan(k,:), collisionEnv, SkippedSelfCollisions="parent"))
        error('PalletDiag:pathCheck', 'Box ID %d, graspState=%d: sample %d of the final path collides',...
              double(ID), double(graspState),k);
    end
end
% Move the samples into one of fixed dimension
fixedDimInterpPlan = zeros(NUMDOF, NUMPATHSAMPLES);
fixedDimInterpPlan(:,1:numComputedSamples) = interpolatedPlan(1:numComputedSamples,:)';

% Pad the end of the output matrix with the goal state if the
% interpolated plan doesn't have enough samples
if numComputedSamples < NUMPATHSAMPLES
    fixedDimInterpPlan(:,(numComputedSamples+1):NUMPATHSAMPLES) = repmat(goalConfig(:), 1, NUMPATHSAMPLES-numComputedSamples);
else
    fixedDimInterpPlan = fixedDimInterpPlan(:,1:NUMPATHSAMPLES);
end

% Restore the random number generator to the previously stored seed.
rng(prevseed);

end