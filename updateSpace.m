function SR = updateSpace(SR, s, b, c, palletBoxes)
% Split every free rectangle overlapped by box b = [x y w d]
tol = 1e-9;
lb = b.lb;
wb = b.wb;
hb = b.hb;
newSR = zeros(0, 6);
if isempty(SR)
    return;
end
for f = 1:size(SR, 1)
    r = SR(f, :);
    noOverlap = s(1) >= r(1)+r(4)-tol || s(1)+c*lb <= r(1)+tol || ...
                s(2) >= r(2)+r(5)-tol || s(2)+c*wb <= r(2)+tol || ...
                s(3) >= r(3) + r(6) - tol || s(3) + hb <= r(3) + tol;
    if noOverlap
        newSR(end+1, :) = r; %#ok<AGROW>
        continue;
    end
    if s(1) > r(1) + tol                    % left piece
        newSR(end+1, :) = [r(1) r(2) r(3) s(1)-r(1) r(5) r(6)]; %#ok<AGROW>
    end
    if s(1)+c*lb < r(1)+r(4) - tol          % right piece
        newSR(end+1, :) = [s(1)+c*lb r(2) r(3) r(1)+r(4)-s(1)-c*lb r(5) r(6)]; %#ok<AGROW>
    end
    if s(2) > r(2) + tol                    % front piece
        newSR(end+1, :) = [r(1) r(2) r(3) r(4) s(2)-r(2) r(6)]; %#ok<AGROW>
    end
    if s(2)+c*wb < r(2)+r(5) - tol          % back piece
        newSR(end+1, :) = [r(1) s(2)+c*wb r(3) r(4) r(2)+r(5)-s(2)-c*wb r(6)]; %#ok<AGROW>
    end
    if s(3)+hb < r(3)+r(6) - tol          % back piece
        newSR(end+1, :) = [s(1) s(2) s(3)+hb c*lb c*wb r(3)+r(6)-s(3)-hb]; %#ok<AGROW>
    end
end
% Remove rectangles fully contained in another one (keep one copy of duplicates)
keep = true(size(newSR, 1), 1);
for a = 1:size(newSR, 1)
    for k = 1:size(newSR, 1)
        if a ~= k && keep(k) && isInside1(newSR(a,:), newSR(k,:))
            sameRect = all(abs(newSR(a,:) - newSR(k,:)) < tol);
            if ~sameRect || k < a
                keep(a) = false;
                break;
            end
        end
    end
end
SR = newSR(keep, :);
valid = true(1, size(SR,1));
for idx = 1:size(SR,1)
    r = SR(idx,:);
    for j = 1:size(palletBoxes,1)
        p = palletBoxes(j, :);
        if p(5) + p(8) > r(3) + tol && ...
           r(1) < p(3) + c*p(6) - tol && p(3) < r(1) + r(4) - tol && ...
           r(2) < p(4) + c*p(7) - tol && p(4) < r(2) + r(5) - tol
           valid(idx) = false;
           break;
        end
    end
end
SR = SR(valid, :);
end