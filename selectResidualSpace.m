function [s, idx] = selectResidualSpace(SR, W, H)
scores = SR(:,1) * W * H + SR(:,2) * H + SR(:,3);
[~, idx] = min(scores);
s = SR(idx, :);
end