function [stable, ratio] = isBoxStable(pos, supporters, z_new)
%ISBOXSTABLE Vertical support test (section 3.2)
%   pos        : [x y w d] of the box to test (already oriented)
%   supporters : N x 4 matrix [x y w d], one row per box whose TOP is at z_new
%   z_new      : height of the bottom face of the tested box [m]
%   stable     : true if >= 70 % of the base is supported OR the 4 corners are
tol = 1e-9;
if z_new <= tol                  % on the pallet deck
    stable = true;
    ratio  = 1;
    return;
end
corners = [pos(1)          pos(2);
    pos(1) + pos(3) pos(2);
    pos(1)          pos(2) + pos(4);
    pos(1) + pos(3) pos(2) + pos(4)];
cornerOK = false(4, 1);
overlap_area = 0;
for j = 1:size(supporters, 1)
    b = supporters(j, :);
    overlapX = max(0, min(pos(1) + pos(3), b(1) + b(3)) - max(pos(1), b(1)));
    overlapY = max(0, min(pos(2) + pos(4), b(2) + b(4)) - max(pos(2), b(2)));
    overlap_area = overlap_area + overlapX * overlapY;
    inX = corners(:, 1) >= b(1) - tol & corners(:, 1) <= b(1) + b(3) + tol;
    inY = corners(:, 2) >= b(2) - tol & corners(:, 2) <= b(2) + b(4) + tol;
    cornerOK = cornerOK | (inX & inY);
end
ratio  = overlap_area / (pos(3) * pos(4));
stable = (ratio >= 0.7 - 1e-6) || all(cornerOK);
end