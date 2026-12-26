function [s, idx] = selectResidualSpace(SR, W, H)
XYZ = round(SR(:, 1:3) * 1000);
x = XYZ(:,1);y = XYZ(:,2);z = XYZ(:,3);
W_int = round(W*1000);
H_int = round(H*1000);
scores = x * W_int * H_int + y * H_int + z;
[~, idx] = min(scores);
s = SR(idx, :);
end