function [y, cache] = nfForward(model, X)
% NFFORWARD  Forward pass through the 5-layer ANFIS network.
%
% Inputs:
%   model : struct from nfInitModel (possibly trained)
%   X     : N x 2 matrix [e, de]
%
% Outputs:
%   y     : N x 1 network output (normalized control signal in ~[-1, 1])
%   cache : struct with intermediate quantities, used by nfBackward

    e  = X(:, 1);
    de = X(:, 2);
    N  = size(X, 1);

    % ------------- Layer 1: membership values -------------
    [mu1, dmu1_dc, dmu1_ds] = nfGaussMF(e,  model.c1, model.sigma1);   % N x numMF1
    [mu2, dmu2_dc, dmu2_ds] = nfGaussMF(de, model.c2, model.sigma2);   % N x numMF2

    % ------------- Layer 2: firing strengths (prod-AND) -------------
    i_idx = model.ruleMap(:, 1);       % numRules x 1
    j_idx = model.ruleMap(:, 2);
    w = mu1(:, i_idx) .* mu2(:, j_idx);   % N x numRules

    % ------------- Layer 3: normalized firing strength -------------
    S = sum(w, 2);                        % N x 1
    S = max(S, 1e-12);                    % numerical guard
    w_bar = w ./ S;                       % N x numRules

    % ------------- Layer 4: rule outputs (consequents) -------------
    R = model.numRules;
    if strcmp(model.consequentType, 'linear')
        p = model.consequents(:, 1)';   % 1 x R
        q = model.consequents(:, 2)';
        r = model.consequents(:, 3)';
        f = e .* p + de .* q + r;       % N x R (broadcast)
    else  % constant
        cVec = model.consequents(:, 1)';
        f = repmat(cVec, N, 1);
    end

    % ------------- Layer 5: weighted sum -------------
    y = sum(w_bar .* f, 2);              % N x 1

    % ------------- Cache for backward pass -------------
    if nargout > 1
        cache.e        = e;
        cache.de       = de;
        cache.mu1      = mu1;
        cache.mu2      = mu2;
        cache.dmu1_dc  = dmu1_dc;
        cache.dmu1_ds  = dmu1_ds;
        cache.dmu2_dc  = dmu2_dc;
        cache.dmu2_ds  = dmu2_ds;
        cache.w        = w;
        cache.w_bar    = w_bar;
        cache.S        = S;
        cache.f        = f;
        cache.i_idx    = i_idx;
        cache.j_idx    = j_idx;
    end
end
