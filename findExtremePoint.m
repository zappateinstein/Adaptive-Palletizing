function [p, pos, zb, rot, loadNew] = findExtremePoint(bx, results, placedLL, placedM, ...
    loadOn, pallets, palletW, palletD, maxH, maxW, allowRotation, opts)
% Extreme point heuristic (Crainic et al., 2008) used for leftover boxes.
% Candidate points of a pallet: the deck corner and, for every placed box,
% (x+w, y, z), (x, y+d, z) and (x, y, z+h). Points are tried lowest first
% (z, then y, then x). A position is accepted if its collision block is inside
% the pallet, below the height limit, within the weight limit, does not overlap
% another collision block, is supported (70 % / 4 corners) and respects load bearing.
% Returns p = [] if the box fits on none of the given pallets.
tol = 1e-9;
p = [];  pos = [];  zb = [];  rot = [];  loadNew = loadOn;
dims = [bx.L bx.W; bx.W bx.L];
nOrient = 1 + double(allowRotation);
m = (opts.Clearance - 1) / 2;

for pal = pallets
    onP = find(results(:, 2) == pal);
    if sum(placedM(onP)) + bx.m > maxW
        continue;
    end
    R = results(onP, :);
    pts = [0 0 0];
    for k = 1:size(R, 1)
        bx0 = R(k,3) - m*R(k,6);
        by0 = R(k,4) - m*R(k,7);

        bx1 = R(k,3) + (1+m)*R(k,6);
        by1 = R(k,4) + (1+m)*R(k,7);

        pts = [pts; bx1 by0 R(k,5); ...
            bx0 by1 R(k,5); ...
            bx0 by0 R(k,5)+R(k,8)]; %#ok<AGROW>
    end
    pts = unique(pts, 'rows');
    pts = sortrows(pts, [3 2 1]);

    for q = 1:size(pts, 1)
        x = pts(q, 1);  y = pts(q, 2);  z = pts(q, 3);
        for r = 1:nOrient
            w = dims(r, 1);  d = dims(r, 2);
            % The extreme point is the collision-block corner
            % Calculate the real box corner inside that block

            xr = x + m*w;
            yr = y + m*d;
            % Keep the full collision block inside the pallet edges
            if x < -tol || x + opts.Clearance*w > palletW + tol || ...
                    y < -tol || y + opts.Clearance*d > palletD + tol || ...
                    z + bx.H > maxH + tol
                continue;
            end
            if ~isReachable([xr yr w d], opts)
                continue;
            end

            % No overlap between collision blocks (3D)
            ov = ...
                (R(:,3) - m*R(:,6)) < (x + opts.Clearance*w) - tol & ...
                x < (R(:,3) + (1+m)*R(:,6)) - tol & ...
                (R(:,4) - m*R(:,7)) < (y + opts.Clearance*d) - tol & ...
                y < (R(:,4) + (1+m)*R(:,7)) - tol & ...
                R(:,5) < z + bx.H - tol & ...
                z < R(:,5) + R(:,8) - tol;
            if any(ov)
                continue;
            end

            % Vertical support (physics: real footprint)
            if z > tol
                isBelow = abs(R(:,5) + R(:,8) - z) <= 0.01;
                if ~isBoxStable([xr yr w d], R(isBelow, [3 4 6 7]), z)
                    continue;
                end
            end

            % Load bearing (physics: real footprint)
            ln = addLoad(loadOn, results, [xr yr w d], bx.m, pal, z);
            if any(ln > placedLL + tol)
                continue;
            end
            p = pal;  pos = [xr yr w d];  zb = z;  rot = r - 1;  loadNew = ln;
            return;
        end
    end
end
end