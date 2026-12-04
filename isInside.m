function tf = isInside(a, b)
% True if rectangle a lies entirely inside rectangle b
tol = 1e-9;
tf = a(1) >= b(1) - tol && a(2) >= b(2) - tol && ...
    a(1) + a(3) <= b(1) + b(3) + tol && a(2) + a(4) <= b(2) + b(4) + tol;
end