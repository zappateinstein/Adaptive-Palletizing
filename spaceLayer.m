function [newPos, ok] = spaceLayer(topPos, botPos, palletW, palletD, clearance)
% SOCP spacing of a layer on the layer below (section 3.2, [SMLSOCP])
newPos = topPos;  ok = false;
if exist('coneprog', 'file') ~= 2 || isempty(botPos)
    return;
end
nT = size(topPos, 1);
nB = size(botPos, 1);
nVar = 2*nT + 6*nT*nB;
iCx = @(i) i;
iCy = @(i) nT + i;
iP  = @(i, j, k) 2*nT + ((i-1)*nB + (j-1))*6 + k;

m = (clearance - 1) / 2;   % single-side margin fraction (0.05 when clearance = 1.1)

f  = zeros(nVar, 1);
lb = zeros(nVar, 1);
ub = inf(nVar, 1);
rows = [];  cols = [];  vals = [];  bvec = [];  r = 0;

for i = 1:nT
    p  = topPos(i, :);
    wi = p(3);  di = p(4);   % PHYSICS: real box dimensions for support

    J = find(rectOverlap(p, botPos) > 1e-9);
    if isempty(J)
        ci = p(1:2) + p(3:4)/2;
        cb = botPos(:, 1:2) + botPos(:, 3:4)/2;
        [~, J] = min(sum((cb - ci).^2, 2));
    end

    for j = 1:nB
        bx = botPos(j, 1);  by = botPos(j, 2);  wj = botPos(j, 3);  dj = botPos(j, 4);
        sx = iP(i, j, 5);  sy = iP(i, j, 6);
        f([sx sy]) = 1;

        [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, [iP(i,j,1) iCx(i)], [1 -1], wi);
        [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, iP(i,j,1), 1, bx + wj);
        [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, [iCx(i) iP(i,j,2)], [1 -1], 0);
        [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, iP(i,j,2), -1, -bx);
        [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, [iP(i,j,3) iCy(i)], [1 -1], di);
        [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, iP(i,j,3), 1, by + dj);
        [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, [iCy(i) iP(i,j,4)], [1 -1], 0);
        [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, iP(i,j,4), -1, -by);

        if ismember(j, J)
            [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, [iP(i,j,1) iP(i,j,2) sx], [1 -1 -1], 0);
            [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, [iP(i,j,3) iP(i,j,4) sy], [1 -1 -1], 0);
            [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, [sx iP(i,j,1) iP(i,j,2)], [1 -1 1], 0);
            [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, [sy iP(i,j,3) iP(i,j,4)], [1 -1 1], 0);
        else
            ub([sx sy]) = 0;
        end
    end
end

% SPACE (12)-(13): Keep collision blocks separated
for i = 1:nT
    for k = 1:nT
        if i == k
            continue;
        end
        if topPos(i,1) + topPos(i,3) <= topPos(k,1) + 1e-9          % i left of k
            [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, ...
                [iCx(i) iCx(k)], [1 -1], -(1 + m)*topPos(i,3) - m*topPos(k,3));
        end
        if topPos(i,2) + topPos(i,4) <= topPos(k,2) + 1e-9          % i in front of k
            [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, ...
                [iCy(i) iCy(k)], [1 -1], -(1 + m)*topPos(i,4) - m*topPos(k,4));
        end
    end
end
A = sparse(rows, cols, vals, r, nVar);

% SPACE (14)-(15): Keep full collision blocks inside pallet borders
for i = 1:nT
    lb(iCx(i)) = m * topPos(i,3);
    lb(iCy(i)) = m * topPos(i,4);
    ub(iCx(i)) = palletW - (1 + m) * topPos(i,3);
    ub(iCy(i)) = palletD - (1 + m) * topPos(i,4);
end

% PHYSICS (27): Second-order cone for 70 % real surface support
for i = 1:nT
    Ac = zeros(nB + 1, nVar);
    bc = zeros(nB + 1, 1);
    dc = zeros(nVar, 1);
    for j = 1:nB
        Ac(j, iP(i, j, 5)) =  1;
        Ac(j, iP(i, j, 6)) = -1;
        dc(iP(i, j, 5)) = 1;
        dc(iP(i, j, 6)) = 1;
    end
    bc(end) = -sqrt(2.8 * topPos(i,3) * topPos(i,4));
    soc(i) = secondordercone(Ac, bc, dc, 0); %#ok<AGROW>
end

opts = optimoptions('coneprog', 'Display', 'off');
[x, ~, exitflag] = coneprog(f, soc, A, bvec, [], [], lb, ub, opts);
if exitflag <= 0
    return;
end
newPos = [x(1:nT) x(nT+1:2*nT) topPos(:,3) topPos(:,4)];
ok = true;
end