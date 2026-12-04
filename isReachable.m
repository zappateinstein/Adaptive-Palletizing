
function ok = isReachable(pos, opts)
cx = opts.PalletOrigin(1) + opts.PalletAxes(1) * (pos(:,1) + (pos(:,3)/2));
cy = opts.PalletOrigin(2) + opts.PalletAxes(2) * (pos(:,2) + (pos(:,4)/2));
r = hypot(cx - opts.RobotXY(1), cy - opts.RobotXY(2));
ok = r >= opts.ReachMin & r <= opts.ReachMax;
end