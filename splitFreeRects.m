function F = splitFreeRects(F, b)
% Split every free rectangle overlapped by box b = [x y w d]
tol = 1e-9;
newF = zeros(0, 4);
for f = 1:size(F, 1)
    r = F(f, :);
    noOverlap = b(1) >= r(1)+r(3)-tol || b(1)+b(3) <= r(1)+tol || ...
        b(2) >= r(2)+r(4)-tol || b(2)+b(4) <= r(2)+tol;
    if noOverlap
        newF(end+1, :) = r; %#ok<AGROW>
        continue;
    end
    if b(1) > r(1) + tol                    % left piece
        newF(end+1, :) = [r(1) r(2) b(1)-r(1) r(4)]; %#ok<AGROW>
    end
    if b(1)+b(3) < r(1)+r(3) - tol          % right piece
        newF(end+1, :) = [b(1)+b(3) r(2) r(1)+r(3)-b(1)-b(3) r(4)]; %#ok<AGROW>
    end
    if b(2) > r(2) + tol                    % front piece
        newF(end+1, :) = [r(1) r(2) r(3) b(2)-r(2)]; %#ok<AGROW>
    end
    if b(2)+b(4) < r(2)+r(4) - tol          % back piece
        newF(end+1, :) = [r(1) b(2)+b(4) r(3) r(2)+r(4)-b(2)-b(4)]; %#ok<AGROW>
    end
end
% Remove rectangles fully contained in another one (keep one copy of duplicates)
keep = true(size(newF, 1), 1);
for a = 1:size(newF, 1)
    for c = 1:size(newF, 1)
        if a ~= c && keep(c) && isInside(newF(a,:), newF(c,:))
            sameRect = all(abs(newF(a,:) - newF(c,:)) < tol);
            if ~sameRect || c < a
                keep(a) = false;
                break;
            end
        end
    end
end
F = newF(keep, :);
end