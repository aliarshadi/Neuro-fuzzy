function model = nfInitModel(numMF1, numMF2, range1, range2, consequentType)
% NFINITMODEL  Build an empty ANFIS model from scratch.
%
% Inputs:
%   numMF1, numMF2  : number of MFs per input (e.g. 7, 7)
%   range1, range2  : [min max] of each input
%   consequentType  : 'linear' (recommended) or 'constant'
%
% Output model struct:
%   .c1, .sigma1     : 1 x numMF1  premise centers and widths (input 1)
%   .c2, .sigma2     : 1 x numMF2  premise centers and widths (input 2)
%   .numRules        : numMF1 * numMF2
%   .ruleMap         : numRules x 2  rule k uses MFs (i,j)
%   .consequents     : numRules x P  (P=1 constant, P=3 linear)
%   .consequentType  : 'linear' or 'constant'

    if nargin < 5, consequentType = 'linear'; end

    % --- premise centers: evenly spaced across the universe ---
    model.c1 = linspace(range1(1), range1(2), numMF1);
    model.c2 = linspace(range2(1), range2(2), numMF2);

    % --- premise widths: half the spacing -> ~50% overlap (standard) ---
    spacing1 = (range1(2) - range1(1)) / max(numMF1 - 1, 1);
    spacing2 = (range2(2) - range2(1)) / max(numMF2 - 1, 1);
    model.sigma1 = (spacing1 / 2) * ones(1, numMF1);
    model.sigma2 = (spacing2 / 2) * ones(1, numMF2);

    % --- rule map: cartesian product of (i, j) ---
    model.numRules = numMF1 * numMF2;
    [I, J] = ndgrid(1:numMF1, 1:numMF2);
    model.ruleMap = [I(:), J(:)];        % numRules x 2

    % --- consequents (start at zero, LSE will fill them) ---
    switch lower(consequentType)
        case 'constant'
            model.consequents = zeros(model.numRules, 1);
        case 'linear'
            model.consequents = zeros(model.numRules, 3);  % [p q r] per rule
        otherwise
            error('consequentType must be ''linear'' or ''constant''.');
    end

    % --- store config ---
    model.consequentType = lower(consequentType);
    model.numMF1 = numMF1;
    model.numMF2 = numMF2;
    model.range1 = range1;
    model.range2 = range2;
end
