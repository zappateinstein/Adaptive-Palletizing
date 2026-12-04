function poses = palletToWorld(results, origin, axesDir, deckZ)
xc = results(:,3) + results(:,6)/2;
yc = results(:,4) + results(:,7)/2;
xw = origin(1) + axesDir(1) * xc;
yw = origin(2) + axesDir(2) * yc;
zw  = deckZ + results(:,5) + results(:,8);       % top face of the box
yaw = results(:,9) * pi/2;                       % 0 or 90 degrees
poses = [results(:,1:2) xw yw zw yaw];
end