
function a = rectOverlap(p, B)
% Overlap area of rectangle p = [x y w d] with every row of B
ox = max(0, min(p(1)+p(3), B(:,1)+B(:,3)) - max(p(1), B(:,1)));
oy = max(0, min(p(2)+p(4), B(:,2)+B(:,4)) - max(p(2), B(:,2)));
a = ox .* oy;
end