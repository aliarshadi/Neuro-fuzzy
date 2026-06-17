function model = nfLSE(model, X, y_target)
% NFLSE  Closed-form Least-Squares Estimation of consequent parameters.
%   Premise parameters (c, sigma) are held fixed.
%   Builds the design matrix A so that  A * theta ≈ y_target,
%   then solves theta = A \ y_target.
%
%   For LINEAR consequents: theta = [p_1; q_1; r_1; p_2; q_2; r_2; ...]
%     Row n of A = [w̄_1*e_n, w̄_1*de_n, w̄_1, w̄_2*e_n, w̄_2*de_n, w̄_2, ...]
%   For CONSTANT consequents: theta = [c_1; c_2; ...; c_R]
%     Row n of A = [w̄_1, w̄_2, ..., w̄_R]

    e  = X(:, 1);
    de = X(:, 2);
    N  = size(X, 1);
    R  = model.numRules;

    % Need the normalized firing strengths only:
    [~, cache] = nfForward(model, X);
    w_bar = cache.w_bar;   % N x R

    if strcmp(model.consequentType, 'linear')
        % Build A of size N x (3R) by interleaving columns
        A = zeros(N, 3 * R);
        A(:, 1:3:end) = w_bar .* e;     % coefficients for p_k
        A(:, 2:3:end) = w_bar .* de;    % coefficients for q_k
        A(:, 3:3:end) = w_bar;          % coefficients for r_k

        % Solve in least-squares sense (MATLAB picks QR/pivot automatically)
        theta = A \ y_target;

        % Reshape into R x 3 matrix:  row k = [p_k, q_k, r_k]
        model.consequents = reshape(theta, 3, R)';
    else
        % constant case
        theta = w_bar \ y_target;
        model.consequents = theta;
    end
end
