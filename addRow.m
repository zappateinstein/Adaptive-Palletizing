function [rows, cols, vals, bvec, r] = addRow(rows, cols, vals, bvec, r, c, v, rhs)
% Add one inequality  sum(v .* x(c)) <= rhs  to the sparse lists
r = r + 1;
rows = [rows, r * ones(1, numel(c))];
cols = [cols, c];
vals = [vals, v];
bvec(r, 1) = rhs;
end