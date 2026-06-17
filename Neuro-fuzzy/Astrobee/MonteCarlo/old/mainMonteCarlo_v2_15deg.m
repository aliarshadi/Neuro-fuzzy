% Monte Carlo Analysis main file
clc; clear all; close all;
addpath(genpath('../simulator'));
addpath(genpath('fnc'));
% Parameters to set at the beginning
numSims = 5000;
window_size = 0.2*numSims;
controllers = {'fuzzy'}; % 'fuzzy', 'pid', 'hinf'
vers = 'CentalT_5ksims';
r_T0 = 20;
r_T = [r_T0, 0, 0];
r_T_str = sprintf('[%.0f,%.0f,%.0f]', r_T(1), r_T(2), r_T(3));
t0 = 0; % s
t1 = 5; % s
t2 = 30;% s

%% Define ranges for parameters
inertiaRange =  [0.5, 1.5];   % Range for Ixx, Iyy, Izz scaling factors
torqueRange =   [0.5, 1.1];   % Range for MaxTorques scaling (50% to 100% of original)
Ixx0 = 0.15342798829078674;
Iyy0 = 0.14271405339241028;
Izz0 = 0.16230276226997375;
Tmax0 = [0.089, 0.040, 0.048]; % Original maximum torques [X, Y, Z] (reordered from [Z, Y, X])
rng('default') % For reproducibility
mu_inertia = 1;
sigma_inertia = (1 - 0.5) / 3;  % ~0.1667, for cover 0.5-1.5 in ~99.7%
alpha_beta = 8;  % Big for peack near 1
beta_beta = 1;   % Low to be far away of 0.5
params = {'Ixx', 'Iyy', 'Izz', 'TmaxX', 'TmaxY', 'TmaxZ'};

% Preallocate error data
time = [];
fuzzyResults = struct('Ixx', [], 'Iyy', [], 'Izz', [], 'TmaxX', [], 'TmaxY', [], 'TmaxZ', [], ...
    'errorSignal', [], 'costSignal', [], 'error', [], 'cost', [], 'torque', [], 'quat', []);
pidResults = struct('Ixx', [], 'Iyy', [], 'Izz', [], 'TmaxX', [], 'TmaxY', [], 'TmaxZ', [], ...
    'errorSignal', [], 'costSignal', [], 'error', [], 'cost', [], 'torque', [], 'quat', []);
hinfResults = struct('Ixx', [], 'Iyy', [], 'Izz', [], 'TmaxX', [], 'TmaxY', [], 'TmaxZ', [], ...
    'errorSignal', [], 'costSignal', [], 'error', [], 'cost', [], 'torque', [], 'quat', []);
%%
for ctrl = controllers
    for sim = 1:numSims
        % Initialize CONST
        CONST = fncInit();
        CONST.Control.Config = ctrl{1};

        % Generate random inertia values
        Ixx = (inertiaRange(1) + (inertiaRange(2) - inertiaRange(1)) * rand()) * Ixx0;
        Iyy = (inertiaRange(1) + (inertiaRange(2) - inertiaRange(1)) * rand()) * Iyy0;
        Izz = (inertiaRange(1) + (inertiaRange(2) - inertiaRange(1)) * rand()) * Izz0;
        CONST.Satellite.Inertia = [Ixx, 0, 0; 0, Iyy, 0; 0, 0, Izz];

        % Generate random maximum torque values
        TmaxX = (torqueRange(1) + (torqueRange(2) - torqueRange(1)) * rand()) * Tmax0(1);
        TmaxY = (torqueRange(1) + (torqueRange(2) - torqueRange(1)) * rand()) * Tmax0(2);
        TmaxZ = (torqueRange(1) + (torqueRange(2) - torqueRange(1)) * rand()) * Tmax0(3);
        CONST.Satellite.MaxTorques = [TmaxX, TmaxY, TmaxZ];

        % Set fixed desired angles
        CONST.State.r_T = deg2rad(r_T);
        CONST.State.q_T = eul2quat([r_T(3), r_T(2), r_T(1)], 'ZYX');

        % Run simulation
        CONST = runSimulationMC(CONST, r_T, t0, t1, t2);
        q_p = CONST.CurrentState.q_p;
        c_p = CONST.CurrentState.c_p;
        q_e = CONST.CurrentState.q_err;

        % Calculate Score
        Score = zeros(3,2);
        for jj = 1:3
            axis = jj;
            Score(jj,:) = rateFcnMC_Astrobee(CONST, axis);
        end
        error = sqrt(Score(1,1)^2 + Score(2,1)^2 + Score(3,1)^2);
        cost = sqrt(Score(1,2)^2 + Score(2,2)^2 + Score(3,2)^2);

        % Compute evolution signals
        errorSignal = zeros(size(q_p, 1), 1);
        for i = 1:size(q_p, 1)
            q_et = q_e(i,:);
            errorSignal(i) = 2 * atan2(norm(q_et(2:4)), q_et(1));
        end
        costSignal = sqrt(sum((c_p).^2, 2));

        % Store results
        if strcmp(ctrl{1}, 'fuzzy')
            fuzzyResults(sim).Ixx = Ixx;
            fuzzyResults(sim).Iyy = Iyy;
            fuzzyResults(sim).Izz = Izz;
            fuzzyResults(sim).TmaxX = TmaxX;
            fuzzyResults(sim).TmaxY = TmaxY;
            fuzzyResults(sim).TmaxZ = TmaxZ;
            fuzzyResults(sim).errorSignal = errorSignal;
            fuzzyResults(sim).costSignal = costSignal;
            fuzzyResults(sim).error = error;
            fuzzyResults(sim).cost = cost;
            fuzzyResults(sim).torque = c_p;
            fuzzyResults(sim).quat = q_p;
        elseif strcmp(ctrl{1}, 'pid')
            pidResults(sim).Ixx = Ixx;
            pidResults(sim).Iyy = Iyy;
            pidResults(sim).Izz = Izz;
            pidResults(sim).TmaxX = TmaxX;
            pidResults(sim).TmaxY = TmaxY;
            pidResults(sim).TmaxZ = TmaxZ;
            pidResults(sim).errorSignal = errorSignal;
            pidResults(sim).costSignal = costSignal;
            pidResults(sim).error = error;
            pidResults(sim).cost = cost;
            pidResults(sim).torque = c_p;
            pidResults(sim).quat = q_p;
        elseif strcmp(ctrl{1}, 'hinf')
            hinfResults(sim).Ixx = Ixx;
            hinfResults(sim).Iyy = Iyy;
            hinfResults(sim).Izz = Izz;
            hinfResults(sim).TmaxX = TmaxX;
            hinfResults(sim).TmaxY = TmaxY;
            hinfResults(sim).TmaxZ = TmaxZ;
            hinfResults(sim).errorSignal = errorSignal;
            hinfResults(sim).costSignal = costSignal;
            hinfResults(sim).error = error;
            hinfResults(sim).cost = cost;
            hinfResults(sim).torque = c_p;
            hinfResults(sim).quat = q_p;
        else
            return; % Unknown controller
        end

        if sim == 1
            time = CONST.Time.Total;
        end
    end
end

%% Plotting

for ctrl = controllers
    if strcmp(ctrl, 'fuzzy')
        results = fuzzyResults;
        figTitle = 'Fuzzy Controller';
    elseif strcmp(ctrl, 'pid')
        results = pidResults;
        figTitle = 'PID Controller';
    elseif strcmp(ctrl, 'hinf')
        results = hinfResults;
        figTitle = 'Hinf Controller';
    else
        return; % Unknown controller
    end

    % Preallocate averagedResults
    averagedResults = struct();
    for p = 1:length(params)
        averagedResults.([params{p} '_meanCost']) = [];
        averagedResults.([params{p} '_meanError']) = [];
    end

    % Figure 1: Subplots of parameters vs. cost and error
    figure('Name', [figTitle ' - Parameters vs Cost/Error - ' r_T_str ' deg']);
    for i = 1:6

        param = params{i};
        param_values = [results.(param)];  % Vector de valores del param para todas sims
        cost_values = [results.cost];
        error_values = [results.error];

        % Ordenar por parámetro
        [sorted_param, sort_idx] = sort(param_values);
        sorted_cost = cost_values(sort_idx);
        sorted_error = error_values(sort_idx);

        % Calcular medias móviles
        mean_cost = movmean(sorted_cost, window_size);
        mean_error = movmean(sorted_error, window_size);

        % Store for saving (2D arrays: row1=mean_param, row2=mean_metric)
        averagedResults.([params{i} '_meanCost']) = [sorted_param; mean_cost]';
        averagedResults.([params{i} '_meanError']) = [sorted_param; mean_error]';

        subplot(2, 6, i);
        scatter([results.(params{i})], [results.cost], 10, 'b', 'filled'); hold on;
        scatter(sorted_param, mean_cost, 10, 'r', 'filled');
        ylabel('Cost');
        grid on; hold off;

        subplot(2, 6, i+6);
        scatter([results.(params{i})], [results.error], 10, 'b', 'filled'); hold on;
        scatter(sorted_param, mean_error, 10, 'r', 'filled');
        xlabel(params{i});
        ylabel('Error');
        grid on; hold off;
    end
    sgtitle([figTitle ' - Parameters vs Cost/Error - ' r_T_str ' deg']);
    % Fix layout for consistent viewing on reopen (wide for 2x6 grid)
    set(gcf, 'Position', [100, 100, 1400, 700]);  % [left, bottom, width, height]

    % Figure 2: Time evolution of error and cost
    figure('Name', [figTitle ' - Time Evolution - ' r_T_str ' deg']);
    for i = 1:length(results)
        subplot(2, 1, 1);
        plot(time, results(i).errorSignal);
        hold on;
        xlabel('Time (s)');
        ylabel('Error');
        title([figTitle ' - Error Evolution - ' r_T_str ' deg']);
        grid on;
        subplot(2, 1, 2);
        plot(time, results(i).costSignal);
        hold on;
        xlabel('Time (s)');
        ylabel('Cost');
        title([figTitle ' - Cost Evolution - ' r_T_str ' deg']);
        grid on;
    end
    hold off;

    % Figure 3: Time evolution of Euler angles and torque
    figure('Name', [figTitle ' - Euler Angles and Torque Evolution - ' r_T_str ' deg']);
    for i = 1:length(results)*0.1
        q_p = results(i).quat;
        r_p0 = quat2eul(q_p, 'ZYX');
        r_p = r_p0 * 180 / pi;
        c_p = results(i).torque;

        subplot(2, 1, 1);
        plot(time, r_p(:, 3)); hold on;
        plot(time, r_p(:, 2)); hold on;
        plot(time, r_p(:, 1)); hold on;
        xlabel('Time (s)');
        ylabel('Euler Angles (deg)');
        title([figTitle ' - Euler Angles Evolution - ' r_T_str ' deg']);
        grid on;

        subplot(2, 1, 2);
        plot(time, c_p(:, 1)); hold on;
        plot(time, c_p(:, 2)); hold on;
        plot(time, c_p(:, 3)); hold on;
        xlabel('Time (s)');
        ylabel('Torque (N·m)');
        title([figTitle ' - Torque Evolution - ' r_T_str ' deg']);
        grid on;
    end
    hold off;

    % Store results
    if strcmp(ctrl, 'fuzzy')
        save(['outputs/FuzzyResults_' vers '_' r_T_str '.mat'], 'fuzzyResults');
        figure(1); savefig(['outputs/Fuzzy_ParametersVsCostError_' vers '_' r_T_str '.fig']);
        figure(2); savefig(['outputs/Fuzzy_TimeEvolution_' vers '_' r_T_str '.fig']);
        figure(3); savefig(['outputs/Fuzzy_TimeEvolution_angle_torque_' vers '_' r_T_str '.fig']);
        save(['outputs/AveragedFuzzyResults_' vers '_' r_T_str '.mat'], 'averagedResults');
    elseif strcmp(ctrl, 'pid')
        save(['outputs/PIDResults_' vers '_' r_T_str '.mat'], 'pidResults');
        figure(1); savefig(['outputs/PID_ParametersVsCostError_' vers '_' r_T_str '.fig']);
        figure(2); savefig(['outputs/PID_TimeEvolution_' vers '_' r_T_str '.fig']);
        figure(3); savefig(['outputs/PID_TimeEvolution_angle_torque_' vers '_' r_T_str '.fig']);
        save(['outputs/AveragedPIDResults_' vers '_' r_T_str '.mat'], 'averagedResults');
    elseif strcmp(ctrl, 'hinf')
        save(['outputs/HinfResults_' vers '_' r_T_str '.mat'], 'hinfResults');
        figure(1); savefig(['outputs/Hinf_ParametersVsCostError_' vers '_' r_T_str '.fig']);
        figure(2); savefig(['outputs/Hinf_TimeEvolution_' vers '_' r_T_str '.fig']);
        figure(3); savefig(['outputs/Hinf_TimeEvolution_angle_torque_' vers '_' r_T_str '.fig']);
        save(['outputs/AveragedHinfResults_' vers '_' r_T_str '.mat'], 'averagedResults');
    else
        return; % Unknown controller
    end

end

