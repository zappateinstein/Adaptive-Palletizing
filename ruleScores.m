function [s1, s2] = ruleScores(rule, w, d, fr)
% Scores of placing a w x d box at the corner of free rectangle fr = [x y w d].
% Smaller is better; s2 breaks ties.
leftW = fr(3) - w;
leftD = fr(4) - d;
switch rule
    case 'BSSF'                          % Best Short Side Fit
        s1 = min(leftW, leftD);   s2 = max(leftW, leftD);
    case 'BLSF'                          % Best Long Side Fit
        s1 = max(leftW, leftD);   s2 = min(leftW, leftD);
    case 'BAF'                           % Best Area Fit
        s1 = fr(3) * fr(4) - w * d;   s2 = min(leftW, leftD);
    case 'BL'                            % Bottom-Left
        s1 = fr(2) + d;           s2 = fr(1);
    otherwise
        error('computePalletPlan:unknownRule', 'Unknown rule: %s', rule);
end
end