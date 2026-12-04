function offset = exampleHelperBoxToEEOffset(boxDim)
%EXAMPLEHELPERBOXTOEEOFFSET Translation from box center to end-effector target
%   offset = exampleHelperBoxToEEOffset(boxDim) returns the 1x3 offset [m]
%   that is added to a box's center position to get the target position of
%   the '4cup_assembly' frame, so the suction cups rest on the box's top
%   face. Replaces the fixed [0 0 0.21] constant, which only fits 0.2 m
%   cubes (0.2/2 + 0.11).
%
%   boxDim is [L W H] in meters. The offset is used for both picking from
%   the bench and placing on the pallet, since both positions are box
%   centers.

%#codegen

% Length of the suction cups below the 4cup_assembly frame. Keep this in
% sync with dGripperGap in exampleHelperManipulatorRRT.m.
GRIPPER_GAP = 0.11;

boxHeight = double(boxDim(3));
offset = [0 0 boxHeight/2 + GRIPPER_GAP];
end
