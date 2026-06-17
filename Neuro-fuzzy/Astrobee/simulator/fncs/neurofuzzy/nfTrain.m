function [model, history] = nfTrain(model, X_train, y_train, opts)
% NFTRAIN  Train an ANFIS model using the hybrid algorithm:
%   - LSE step (closed form) to update consequent parameters
%   - Gradient descent with momentum to update premise parameters
%   - Adaptive learning rate (Jang's simple heuristic)
%
% Inputs:
%   model   : initial model from nfInitModel
%   X_train : N x 2 training inputs [e, de]
%   y_train : N x 1 training targets (normalized torque in [-1,1])
%   opts    : optional struct, fields:
%       .epochs        (default 200)
%       .learningRate  (default 0.01)
%       .momentum      (default 0.9)
%       .stepIncrease  (default 1.05)
%       .stepDecrease  (default 0.7)
%       .verbose       (default true)
%       .X_val, .y_val (optional validation set)
%
% Output:
%   model    : trained model
%   history  : struct .trainRMSE (E x 1), .valRMSE (E x 1), .lr (E x 1)

    if nargin < 4 || isempty(opts), opts = struct; end
    if ~isfield(opts,'epochs'),       opts.epochs       = 200;  end
    if ~isfield(opts,'learningRate'), opts.learningRate = 0.01; end
    if ~isfield(opts,'momentum'),     opts.momentum     = 0.9;  end
    if ~isfield(opts,'stepIncrease'), opts.stepIncrease = 1.05; end
    if ~isfield(opts,'stepDecrease'), opts.stepDecrease = 0.7;  end
    if ~isfield(opts,'verbose'),      opts.verbose      = true; end
    hasVal = isfield(opts,'X_val') && ~isempty(opts.X_val);

    % Momentum buffers (velocities)
    v_c1 = zeros(size(model.c1));
    v_s1 = zeros(size(model.sigma1));
    v_c2 = zeros(size(model.c2));
    v_s2 = zeros(size(model.sigma2));

    eta = opts.learningRate;

    E = opts.epochs;
    history.trainRMSE = zeros(E, 1);
    history.lr        = zeros(E, 1);
    if hasVal, history.valRMSE = zeros(E, 1); end

    prev_err = inf;

    for epoch = 1:E
        % ---- (a) LSE update for consequents (very fast convergence) ----
        model = nfLSE(model, X_train, y_train);

        % ---- (b) Forward pass: predictions + cache for gradients ----
        [y_pred, cache] = nfForward(model, X_train);
        train_rmse = sqrt(mean((y_pred - y_train).^2));
        history.trainRMSE(epoch) = train_rmse;
        history.lr(epoch)        = eta;

        % ---- (c) Backward pass: gradients for c, sigma ----
        grads = nfBackward(model, cache, y_pred, y_train);

        % ---- (d) Premise update: gradient descent with momentum ----
        v_c1 = opts.momentum * v_c1 - eta * grads.dE_dc1;
        v_s1 = opts.momentum * v_s1 - eta * grads.dE_dsigma1;
        v_c2 = opts.momentum * v_c2 - eta * grads.dE_dc2;
        v_s2 = opts.momentum * v_s2 - eta * grads.dE_dsigma2;

        model.c1     = model.c1     + v_c1;
        model.sigma1 = model.sigma1 + v_s1;
        model.c2     = model.c2     + v_c2;
        model.sigma2 = model.sigma2 + v_s2;

        % Keep widths positive
        model.sigma1 = max(model.sigma1, 1e-3);
        model.sigma2 = max(model.sigma2, 1e-3);

        % ---- (e) Adaptive learning rate ----
        if train_rmse < prev_err
            eta = eta * opts.stepIncrease;
        else
            eta = eta * opts.stepDecrease;
        end
        eta = min(max(eta, 1e-6), 1.0);
        prev_err = train_rmse;

        % ---- (f) Validation ----
        if hasVal
            y_val_pred = nfForward(model, opts.X_val);
            val_rmse = sqrt(mean((y_val_pred - opts.y_val).^2));
            history.valRMSE(epoch) = val_rmse;
        end

        % ---- (g) Reporting ----
        if opts.verbose && (mod(epoch, 10) == 0 || epoch == 1 || epoch == E)
            if hasVal
                fprintf('Epoch %4d | Train RMSE %.6f | Val RMSE %.6f | eta %.5f\n', ...
                    epoch, train_rmse, val_rmse, eta);
            else
                fprintf('Epoch %4d | Train RMSE %.6f | eta %.5f\n', ...
                    epoch, train_rmse, eta);
            end
        end
    end
end
