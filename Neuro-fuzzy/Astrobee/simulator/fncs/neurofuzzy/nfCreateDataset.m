function nfCreateDataset(axisIndex, numSimulations, savePath, initFcn)
% NFCREATEDATASET  Generate training data for the neuro-fuzzy controller
% of one axis, using the PID controller as the "teacher".
%
% Inputs:
%   axisIndex      : 1, 2 or 3   (X, Y, Z)
%   numSimulations : number of randomized simulations (default 150)
%   savePath       : output .mat (default: inputs/neurofuzzy/nf_dataset_axisN.mat)
%   initFcn        : handle to the init function, e.g. @fncInitOP or @fncInit
%                    (default: auto-detect, prefers fncInitOP)
%
% Output file contains:
%   all_data : N x 3 matrix  [e, de, tau_normalized]

    if nargin < 1 || isempty(axisIndex),      axisIndex      = 1;   end
    if nargin < 2 || isempty(numSimulations), numSimulations = 150; end
    if nargin < 3 || isempty(savePath)
        savePath = fullfile('inputs','neurofuzzy', ...
                            sprintf('nf_dataset_axis%d.mat', axisIndex));
    end
    if nargin < 4 || isempty(initFcn)
        if exist('fncInitOP','file') == 2
            initFcn = @fncInitOP;
        else
            initFcn = @fncInit;
        end
    end

    all_data = [];
    fprintf('Collecting data for axis %d using PID teacher (%d sims)...\n', ...
        axisIndex, numSimulations);

    rng('shuffle');
    for i = 1:numSimulations
        CONST = initFcn();   % fresh CONST (same init your real pipeline uses)

        % Random target in [-90deg, +90deg] per axis
        rand_target = deg2rad((rand(1,3) - 0.5) * 180);
        CONST.State.r_T = rand_target;
        CONST.State.q_T = eul2quat( ...
            [rand_target(3), rand_target(2), rand_target(1)], 'ZYX');

        % Teacher = PID with your existing gains
        CONST.Control.Config = 'pid';

        % Reset histories so each sim starts clean
        CONST.Control.PID.IntegralError = [0; 0; 0];
        CONST.CurrentState.error       = [];
        CONST.CurrentState.deverror    = [];
        CONST.CurrentState.T_controlF0 = [];
        CONST.CurrentState.c_p         = [];
        CONST.CurrentState.q_err       = [];
        CONST.CurrentState.q_p         = [];
        CONST.CurrentState.a_p         = [];
        CONST.Time.Total               = [];

        CONST = fcnDynamicsAstroBee(CONST);

        e_ax   = CONST.CurrentState.error(:,    axisIndex);
        de_ax  = CONST.CurrentState.deverror(:, axisIndex);
        tau_ax = CONST.CurrentState.c_p(:,      axisIndex);   % saturated Nm

        % normalize target to [-1,1] like the fuzzy output
        max_tau  = CONST.Satellite.MaxTorques(axisIndex);
        tau_norm = max(min(tau_ax / max_tau, 1), -1);

        all_data = [all_data; e_ax, de_ax, tau_norm];   %#ok<AGROW>

        if mod(i, 10) == 0 || i == 1
            fprintf('  sim %3d / %3d   total samples: %d\n', ...
                i, numSimulations, size(all_data,1));
        end
    end

    outDir = fileparts(savePath);
    if ~isempty(outDir) && ~exist(outDir, 'dir'), mkdir(outDir); end
    save(savePath, 'all_data');
    fprintf('Saved %d samples to %s\n', size(all_data,1), savePath);
end
