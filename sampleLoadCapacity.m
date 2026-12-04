function cap = sampleLoadCapacity(density)
% Load capacity [kg/m^2] following Table 3 (section 4): first draw the trend
% line with its probability, then draw the value from that line.
% Section 2, Curve 4 (Gamma(127.49,100)) is excluded: its parameters give
% implausible values; the remaining probabilities are renormalized.
u = rand;
if density < 434.64                                   % Section 1
    if u < 0.1684
        cap = 250;                                    % Line 1
    elseif u < 0.1684 + 0.2433
        cap = gamrnd(5.698, 142.857);                 % Curve 1
    elseif u < 0.1684 + 0.2433 + 0.2748
        cap = gamrnd(4.589, 142.857);                 % Curve 2
    else
        cap = gamrnd(12.324, 37.037);                 % Curve 3
    end
elseif density < 617.56                               % Section 2
    if u < 5 / (5 + 29.27)
        cap = 2000;                                   % Line 3
    else
        cap = lognrnd(6.944, 0.143);                  % Curve 5
    end
else                                                  % Section 3
    if u < 0.0485
        cap = 2500;                                   % Line 2
    elseif u < 0.0485 + 0.8102
        cap = 2000;                                   % Line 3
    else
        cap = lognrnd(6.944, 0.143);                  % Curve 5
    end
end
end