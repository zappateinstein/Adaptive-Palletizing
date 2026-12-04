function ok = isLayerStable(pos, supporters, z_layer)
% True if every box of the layer is supported (70 % or 4 corners)
ok = true;
for b = 1:size(pos, 1)
    if ~isBoxStable(pos(b, :), supporters, z_layer)
        ok = false;
        return;
    end
end
end
