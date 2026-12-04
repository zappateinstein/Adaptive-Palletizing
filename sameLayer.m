function tf = sameLayer(A, B, tol)
% True if two layers contain the same boxes at the same positions
tf = false;
[membersA, ia] = sort(A.members);
[membersB, ib] = sort(B.members);
if ~isequal(membersA(:), membersB(:))
    return;
end
posA = A.pos(ia, :);
posB = B.pos(ib, :);
tf = all(abs(posA(:) - posB(:)) < tol);
end
