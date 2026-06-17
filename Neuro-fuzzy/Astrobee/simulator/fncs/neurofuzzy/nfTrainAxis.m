function nfTrainAxis(axisIndex, datasetPath, modelSavePath)
% NFTRAINAXIS  Full training pipeline for one axis (X, Y or Z).
%
%   1. Loads (e, de, tau_norm) data
%   2. Shuffles and splits 80/20 train/validation
%   3. Initializes a 7x7 ANFIS with linear consequents
%   4. Trains with hybrid LSE + gradient descent
%   5. Saves model + training history
%   6. Plots training curves and control surface
%
% RUN THIS FROM the 'simulator/' folder.

    if nargin < 1 || isempty(axisIndex), axisIndex = 1; end
    if nargin < 2 || isempty(datasetPath)
        datasetPath = fullfile('inputs','neurofuzzy', ...
                               sprintf('nf_dataset_axis%d.mat', axisIndex));
    end
    if nargin < 3 || isempty(modelSavePath)
        modelSavePath = fullfile('inputs','neurofuzzy', ...
                                 sprintf('nf_model_axis%d.mat', axisIndex));
    end

    %% --- Load ---
    S = load(datasetPath, 'all_data');
    all_data = S.all_data;
    fprintf('Loaded %d samples for axis %d\n', size(all_data,1), axisIndex);

    %% --- Shuffle and split ---
    rng(42);
    all_data = all_data(randperm(size(all_data,1)), :);
    N = size(all_data, 1);
    N_train = floor(0.8 * N);

    X_train = all_data(1:N_train,     1:2);
    y_train = all_data(1:N_train,     3);
    X_val   = all_data(N_train+1:end, 1:2);
    y_val   = all_data(N_train+1:end, 3);

    %% --- Initialize: 7x7 Gaussian MFs, linear consequents ---
    %  (input1 = error,           range [-1,  1])
    %  (input2 = derivative error, range [-10,10])
    model = nfInitModel(7, 7, [-1 1], [-10 10], 'linear');

    %% --- Training options ---
    opts = struct();
    opts.epochs       = 200;
    opts.learningRate = 0.005;
    opts.momentum     = 0.9;
    opts.X_val        = X_val;
    opts.y_val        = y_val;
    opts.verbose      = true;

    %% --- Train ---
    fprintf('Training axis %d ANFIS...\n', axisIndex);
    [model, history] = nfTrain(model, X_train, y_train, opts);

    %% --- Save ---
    outDir = fileparts(modelSavePath);
    if ~isempty(outDir) && ~exist(outDir, 'dir'), mkdir(outDir); end
    save(modelSavePath, 'model', 'history');
    fprintf('Saved trained model to %s\n', modelSavePath);

    %% --- Plot training curves ---
    figure('Name', sprintf('Axis %d: training curves', axisIndex));
    semilogy(history.trainRMSE, 'b-', 'LineWidth', 1.6); hold on;
    semilogy(history.valRMSE,   'r--','LineWidth', 1.6);
    xlabel('Epoch'); ylabel('RMSE (log scale)');
    grid on; legend('Train','Validation','Location','northeast');
    title(sprintf('Neuro-Fuzzy training - axis %d', axisIndex));

    %% --- Plot control surface ---
    figure('Name', sprintf('Axis %d: control surface', axisIndex));
    [Eg, DEg] = meshgrid(linspace(-1,1,60), linspace(-10,10,60));
    Xg = [Eg(:), DEg(:)];
    Ug = reshape(nfForward(model, Xg), size(Eg));
    surf(Eg, DEg, Ug, 'EdgeAlpha', 0.2);
    xlabel('Error'); ylabel('dError'); zlabel('Normalized torque');
    title(sprintf('Neuro-Fuzzy control surface - axis %d', axisIndex));
    colorbar; view(135, 30);
end
