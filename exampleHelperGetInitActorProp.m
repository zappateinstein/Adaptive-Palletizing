function [baseLoc,baseDim,tableALoc,tableADim,palletLoc,palletDim,tableBLoc,tableBDim,pallet2Loc, pallet2Dim] = exampleHelperGetInitActorProp()
%HELPERGETINITACTORPROP Queries the sim3d world for workspace actor properties

%   Copyright 2024 The MathWorks, Inc.

W = sim3d.World.getWorld(bdroot);
actorList = W.Actors;

% Extract the collision environment
actor1 = actorList.('bufTableA');
maxVertices = max(double(actor1.Vertices));
minVertices = min(double(actor1.Vertices));

boxCenterLoc = (maxVertices + minVertices)/2;
tableADim = maxVertices - minVertices;
objLoc1 = double(actor1.Translation) + boxCenterLoc;
% Convert to SL frame
tableALoc = [objLoc1(1) -objLoc1(2) objLoc1(3)];

% Extract the collision environment
actor2 = actorList.('collBase');
maxVertices = max(double(actor2.Vertices));
minVertices = min(double(actor2.Vertices));
baseDim = maxVertices - minVertices;
objLoc2 = double(actor2.Translation);
    
% Convert to SL frame
baseLoc = [objLoc2(1) -objLoc2(2) objLoc2(3)];

actor3 = actorList.('collPallet');
v   = double(actor3.Vertices);               % corners in the pallet's own frame
yaw = double(actor3.Rotation(3));            % pallet is turned about z
Rz  = [cos(yaw) -sin(yaw); sin(yaw) cos(yaw)];
xy  = (Rz * v(:,1:2)')';                      % turn the corners like the actor
v   = [xy v(:,3)] + double(actor3.Translation);   % corners in the sim3D world

maxVertices = max(v);
minVertices = min(v);
palletDim = maxVertices - minVertices;
objLoc3   = (maxVertices + minVertices)/2;    % centre (Translation already in v)

% Convert to SL frame
palletLoc = [objLoc3(1) -objLoc3(2) objLoc3(3)];

actor5 = actorList.('collPallet2');
v   = double(actor5.Vertices);               % corners in the pallet's own frame
yaw = double(actor5.Rotation(3));            % pallet is turned about z
Rz  = [cos(yaw) -sin(yaw); sin(yaw) cos(yaw)];
xy  = (Rz * v(:,1:2)')';                      % turn the corners like the actor
v   = [xy v(:,3)] + double(actor5.Translation);   % corners in the sim3D world

maxVertices = max(v);
minVertices = min(v);
pallet2Dim = maxVertices - minVertices;
objLoc5   = (maxVertices + minVertices)/2;    % centre (Translation already in v)

% Convert to SL frame
pallet2Loc = [objLoc5(1) -objLoc5(2) objLoc5(3)];

actor4 = actorList.('bufTableB');
maxVertices = max(double(actor4.Vertices));
minVertices = min(double(actor4.Vertices));

boxCenterLoc = (maxVertices + minVertices)/2;
tableBDim = maxVertices - minVertices;
objLoc1 = double(actor4.Translation) + boxCenterLoc;
% Convert to SL frame
tableBLoc = [objLoc1(1) -objLoc1(2) objLoc1(3)];

end