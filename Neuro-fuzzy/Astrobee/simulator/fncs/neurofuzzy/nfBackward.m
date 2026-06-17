function grads = nfBackward(model, cache, y_pred, y_target)
% NFBACKWARD  Compute gradients of mean-squared-error loss w.r.t. the
% PREMISE parameters (centers and widths of the Gaussian MFs).
% Consequent parameters are updated separately by LSE.
%
% The loss is:
%       E = (1/N) * sum_n  ( y_pred(n) - y_target(n) )^2 / 2
%
% Layers (forward):
%   1)  mu_A_i(e),  mu_B_j(de)
%   2)  w_k = mu_A * mu_B
%   3)  w̄_k = w_k / sum(w)
%   4)  f_k = p_k * e + q_k * de + r_k
%   5)  y = sum_k  w̄_k * f_k

    N = numel(y_pred);

    % --- Layer 5: dE/dy ---
    dE_dy = (y_pred - y_target) / N;             % N x 1

    % --- Layer 5 -> 4: dE/d(w̄_k) = dE/dy * f_k ---
    dE_dwbar = dE_dy .* cache.f;                 % N x R

    % --- Layer 3 -> 2: undo the normalization ---
    % w̄_k = w_k / S   =>   dw̄_k/dw_l = (delta_{kl} - w̄_k) / S
    % so:  dE/dw_l = ( dE/dw̄_l - sum_k dE/dw̄_k * w̄_k ) / S
    weighted_sum = sum(dE_dwbar .* cache.w_bar, 2);   % N x 1
    dE_dw        = (dE_dwbar - weighted_sum) ./ cache.S;   % N x R

    % --- Layer 2 -> 1: split firing strength into the two MFs ---
    % w_k = mu1(:, i(k)) * mu2(:, j(k))
    %   dw_k/dmu1(:,i)  = δ(i(k),i) * mu2(:,j(k))
    %   dw_k/dmu2(:,j)  = δ(j(k),j) * mu1(:,i(k))

    numMF1 = model.numMF1;
    numMF2 = model.numMF2;
    i_idx  = cache.i_idx;
    j_idx  = cache.j_idx;

    dE_dmu1 = zeros(N, numMF1);
    dE_dmu2 = zeros(N, numMF2);

    % Sum contributions from all rules sharing each MF
    for i = 1:numMF1
        mask = (i_idx == i);
        if any(mask)
            dE_dmu1(:, i) = sum(dE_dw(:, mask) .* cache.mu2(:, j_idx(mask)), 2);
        end
    end
    for j = 1:numMF2
        mask = (j_idx == j);
        if any(mask)
            dE_dmu2(:, j) = sum(dE_dw(:, mask) .* cache.mu1(:, i_idx(mask)), 2);
        end
    end

    % --- Layer 1: chain through the Gaussian derivatives ---
    grads.dE_dc1     = sum(dE_dmu1 .* cache.dmu1_dc, 1);   % 1 x numMF1
    grads.dE_dsigma1 = sum(dE_dmu1 .* cache.dmu1_ds, 1);
    grads.dE_dc2     = sum(dE_dmu2 .* cache.dmu2_dc, 1);   % 1 x numMF2
    grads.dE_dsigma2 = sum(dE_dmu2 .* cache.dmu2_ds, 1);
end
